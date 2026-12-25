#!/usr/bin/env python3
"""
mision.py — Supervisor de UNA corrida del Proyecto Final (RAV). Lo llama lanzar.sh.

Maquina de estados (metodo ciclo, cada 50 ms):
  ESPERA     -> la simulacion esta lista? (reloj, nodos, poses, LiDAR, suscriptores) -> START
  REGISTRO   -> t = 0 en el START; muestrea con objetivo 10 Hz simulados (la frecuencia
                efectiva medida se guarda en el resumen); los primeros
                segundos confirma que los robots reaccionaron; vigila reloj y poses
  FIN        -> STOP, verificar parada, guardar resumen y graficas

Topicos que escucha: /clock, /gazebo/model_states, /robot_i/drive_command (salida del patron),
  /robot_i/cmd_vel (lo que llega a las ruedas), /robot_i/range_data (LiDAR procesado),
  /voting_broadcast y /majority_broadcast (opiniones)
Topico que publica: /swarm_command (1 = START, 0 = STOP)

Codigo de salida: 0 completa | 4 abortada | 6 Gazebo no arranco (lanzar.sh reintenta)
                  130 interrumpida (Ctrl+C)
"""
import argparse
import os
import signal
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from gazebo_msgs.msg import ModelStates
from rosgraph_msgs.msg import Clock
from communication_interfaces.msg import Int8Message, OpinionMessage, RangeData

import algoritmos
import metricas
import registro

START, STOP = 1, 0
ESPERA_MAX_S = 60.0       # [pared] maximo para que la simulacion este lista
RELOJ_MAX_S = float(os.environ.get('MISION_RELOJ_MAX_S', 45.0))   # [pared] sin /clock -> Gazebo no arranco
CONFIRMAR_MAX_S = 5.0     # [pared] tiempo para que los 5 robots reaccionen al START
DATO_VIEJO_S = 2.0        # [pared] una pose mas vieja que esto se considera perdida
PERDIDA_MAX_S = 5.0       # [pared] reloj, pose, LiDAR o comandos perdidos mas de esto -> se aborta
OPINION_VIEJA_S = 15.0    # [pared] una opinion mas vieja no cuenta para la mayoria (Majority Rule opina cada 5 s)
PARTICIPACION_MIN = 3     # robots con actividad observada para dar una corrida por completa
CAPA_SENSOR = 'lidar_layer'   # nodo que convierte el LiDAR en range_data (uno por robot)
PERIODO_MUESTRA = 0.1     # [simulado] 10 Hz
WORKSPACE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


class Mision(Node):

    def __init__(self, a):
        super().__init__('mision_proyecto_final')
        self.a, self.n = a, a.n
        self.reg = registro.Registro(a.out)
        self.estado = 'ESPERA'
        self.fin_pedido = None            # (estado, codigo, motivo): main() ejecuta terminar()
        self.terminado = False
        self.start_enviado = False
        self.reintento = False
        self.confirmado = False
        self.sin_reaccion = []
        self.pared0 = time.monotonic()
        self.t_sim, self.t_sim_cambio = None, None   # reloj simulado y cuando avanzo (pared)
        self.t0_sim = self.t0_pared = None            # instante del START confirmado
        self.t_start_pared = None                     # instante en que se envio START
        self.prox_muestra, self.muestras, self.huecos = 0.0, 0, 0
        self.params = {}
        self.suscripcion_ok = None
        self.pausas_reloj = []            # pausas > 2 s del reloj simulado (diagnostico)

        # Ultimo dato de cada robot y CUANDO llego (reloj de pared)
        vacio = [None] * self.n
        self.pose, self.pose_t = list(vacio), list(vacio)
        self.drive, self.drive_t = list(vacio), list(vacio)
        self.cmd, self.cmd_t = list(vacio), list(vacio)
        self.scan_t = list(vacio)
        self.opiniones = {}               # robot -> (opinion, instante)
        self.movio = set()                # robots con comando distinto de 0 DESPUES del START
        self.tray = [[] for _ in range(self.n)]
        self.serie = []                   # (t, dist_min, radio, mayoria)
        self.dmin_global = None

        self.pub_swarm = self.create_publisher(Int8Message, '/swarm_command', 10)
        self.pub_cmd = [self.create_publisher(Twist, '/robot_%d/cmd_vel' % i, 10) for i in range(self.n)]
        self.create_subscription(Clock, '/clock', self.al_reloj, qos_profile_sensor_data)
        self.create_subscription(ModelStates, '/gazebo/model_states', self.al_estado, 10)
        for i in range(self.n):
            ns = '/robot_%d' % i
            self.create_subscription(Twist, ns + '/drive_command', self.al_drive(i), 10)
            self.create_subscription(Twist, ns + '/cmd_vel', self.guardar(self.cmd, self.cmd_t, i), 10)
            self.create_subscription(RangeData, ns + '/range_data', self.marcar(self.scan_t, i),
                                     qos_profile_sensor_data)
        for topico in ('/voting_broadcast', '/majority_broadcast'):
            self.create_subscription(OpinionMessage, topico, self.al_opinion(topico), 50)
        # Algoritmos adicionales: un observador escucha su topico de estado y calcula sus metricas
        self.obs = None
        if a.algoritmo == 'formacion':
            self.obs = algoritmos.ObservadorFormacion(self, self.n, a.lider, a.out)
        elif a.algoritmo == 'rodeo':
            self.obs = algoritmos.ObservadorRodeo(self, self.n, a.out)
        self.create_timer(0.05, self.ciclo)
        print('[mision] Opcion %s | %s | %d robots | %.0f s' % (a.opcion, a.nodo, self.n, a.dur), flush=True)

    # ---------- callbacks: solo guardan el ultimo dato y su hora de llegada ----------
    def guardar(self, valores, tiempos, i):
        def cb(msg):
            valores[i], tiempos[i] = msg, time.monotonic()
        return cb

    def al_drive(self, i):
        def cb(msg):
            self.drive[i], self.drive_t[i] = msg, time.monotonic()
            if self.t_start_pared is not None and (abs(msg.linear.x) > 1e-3 or abs(msg.angular.z) > 1e-3):
                self.movio.add(i)
        return cb

    def marcar(self, tiempos, i):
        def cb(_msg):
            tiempos[i] = time.monotonic()
        return cb

    def al_reloj(self, msg):
        t = msg.clock.sec + msg.clock.nanosec * 1e-9
        if self.t_sim is None:
            self.primer_reloj_s = time.monotonic() - self.pared0      # diagnostico de arranque
        elif t > self.t_sim and time.monotonic() - self.t_sim_cambio > 2.0:
            # el reloj estuvo quieto mas de 2 s y vuelve a avanzar: se guarda la pausa (hallazgo H10)
            self.pausas_reloj.append({'desde_lanzamiento_s': round(self.t_sim_cambio - self.pared0, 1),
                                      'duracion_s': round(time.monotonic() - self.t_sim_cambio, 1),
                                      'salto_reloj_sim_s': round(t - self.t_sim, 1),    # cuanto avanzo al volver
                                      'antes_del_start': self.t_start_pared is None})
        if self.t_sim is not None and t < self.t_sim and self.start_enviado:
            # mismo criterio que los patrones propios: CUALQUIER retroceso reinicia sus fases,
            # asi que la corrida ya no es comparable -> se aborta
            self.pedir_fin('abortada', 4, 'el reloj /clock retrocedio %.2f s (simulacion reiniciada)'
                           % (self.t_sim - t))
        if self.t_sim is None or t > self.t_sim:
            self.t_sim_cambio = time.monotonic()
        self.t_sim = t

    def al_estado(self, msg):
        """Pose real de cada robot, buscando el modelo por NOMBRE (robot_i)."""
        ahora = time.monotonic()
        for k, nombre in enumerate(msg.name):
            if nombre.startswith('robot_') and nombre[6:].isdigit() and int(nombre[6:]) < self.n:
                i, p = int(nombre[6:]), msg.pose[k]
                q = p.orientation
                self.pose[i] = (p.position.x, p.position.y, metricas.yaw_de_cuaternion(q.x, q.y, q.z, q.w))
                self.pose_t[i] = ahora

    def al_opinion(self, topico):
        def cb(msg):
            if not 0 <= msg.id < self.n:          # solo cuentan los robots del equipo (0..n-1)
                return
            self.reg.opinion(self.t_rel(), topico, msg.id, msg.opinion)
            if self.a.canal and topico != self.a.canal:
                return                            # la mayoria se calcula SOLO con el canal del patron
            self.opiniones[msg.id] = (msg.opinion, time.monotonic())
        return cb

    # ---------- utilidades ----------
    def t_rel(self):
        return None if self.t0_sim is None or self.t_sim is None else self.t_sim - self.t0_sim

    def pedir_fin(self, estado, codigo, motivo=''):
        """Desde callbacks o Ctrl+C solo se PIDE terminar; main() lo ejecuta fuera del executor."""
        if self.fin_pedido is None:
            self.fin_pedido = (estado, codigo, motivo)

    def enviar(self, valor):
        """Publica START/STOP 3 veces. Un START nunca sale si ya se pidio terminar."""
        for _ in range(3):
            if valor == START and self.fin_pedido is not None:
                return
            self.pub_swarm.publish(Int8Message(data=valor))
            if valor == START:
                self.start_enviado = True    # basta UN START publicado para que al final haya STOP
            time.sleep(0.2)

    def opiniones_frescas(self):
        """{robot: opinion} del canal del patron con menos de OPINION_VIEJA_S de antiguedad."""
        ahora = time.monotonic()
        return {r: o for r, (o, t) in self.opiniones.items() if ahora - t <= OPINION_VIEJA_S}

    def suscritos_swarm_command(self):
        """Nodos de patron (y subnodos) de cada robot suscritos a /swarm_command, leidos del grafo ROS 2.

        Es la verificacion EXPLICITA de que el START puede llegar a cada robot, aunque un robot luego
        se quede quieto legitimamente (p. ej. sin vecinos cerca). Devuelve la lista de faltantes.
        """
        if not hasattr(self, 'get_subscriptions_info_by_topic'):
            return [] if self.count_subscribers('/swarm_command') >= self.n else ['(conteo insuficiente)']
        hay = {(info.node_namespace.rstrip('/') + '/' + info.node_name)
               for info in self.get_subscriptions_info_by_topic('/swarm_command')}
        return ['robot_%d/%s' % (i, nom) for i in range(self.n) for nom in [self.a.nodo] + self.a.subnodos
                if '/robot_%d/%s' % (i, nom) not in hay]

    def poses_frescas(self):
        """Poses (x, y) recientes; una pose vieja cuenta como perdida (None)."""
        ahora = time.monotonic()
        return [None if p is None or ahora - t > DATO_VIEJO_S else (p[0], p[1])
                for p, t in zip(self.pose, self.pose_t)]

    # ---------- maquina de estados ----------
    def ciclo(self):
        if self.fin_pedido is not None:
            return
        if self.estado == 'ESPERA':
            self.paso_espera()
        elif self.estado == 'REGISTRO':
            self.paso_registro()

    def faltantes(self):
        """Condiciones que aun no se cumplen (lista vacia = lista para START)."""
        ahora, falta = time.monotonic(), []
        if self.t_sim_cambio is None or ahora - self.t_sim_cambio > 1.0:
            falta.append('reloj /clock')
        nodos = {ns + '/' + nom for nom, ns in self.get_node_names_and_namespaces()}
        for i in range(self.n):
            for nom in [self.a.nodo, 'hardware_protection_layer'] + self.a.subnodos:
                if '/robot_%d/%s' % (i, nom) not in nodos:
                    falta.append('nodo robot_%d/%s' % (i, nom))
            if self.pose_t[i] is None:
                falta.append('pose robot_%d' % i)
            if self.scan_t[i] is None or ahora - self.scan_t[i] > 1.0:
                falta.append('LiDAR robot_%d' % i)
        falta += ['suscripcion /swarm_command de %s' % x for x in self.suscritos_swarm_command()]
        return falta

    def paso_espera(self):
        ahora = time.monotonic()
        reloj_parado = self.t_sim_cambio is None or ahora - self.t_sim_cambio > 5.0
        if reloj_parado and ahora - self.pared0 > RELOJ_MAX_S:
            # Fallo intermitente de Gazebo 11 al crear varios robots: gzserver muere
            return self.pedir_fin('gazebo_no_arranco', 6, '/clock no avanza tras %.0f s' % RELOJ_MAX_S)
        falta = self.faltantes()
        if falta:
            if ahora - getattr(self, 'ultimo_aviso', self.pared0) >= 10.0:     # avance cada 10 s
                self.ultimo_aviso = ahora
                print('[mision] esperando (%.0f s): %s%s' % (ahora - self.pared0, ', '.join(falta[:4]),
                      ' ...' if len(falta) > 4 else ''), flush=True)
            if ahora - self.pared0 > ESPERA_MAX_S:
                self.pedir_fin('abortada', 4, 'tras %.0f s falta: %s' % (ESPERA_MAX_S, ', '.join(falta[:6])))
            return
        if not self.params:
            # Volcado de parametros (bloquea unos segundos): se hace en este ciclo y el START en
            # el siguiente, con el reloj y las poses ya actualizados.
            # Parametros efectivos de TODOS los robots: patron, subnodos, proteccion y capa del sensor
            nodos = ['/robot_%d/%s' % (i, x) for i in range(self.n)
                     for x in [self.a.nodo, 'hardware_protection_layer', CAPA_SENSOR] + self.a.subnodos]
            self.params = registro.volcar_parametros(self.a.out, nodos)
            fallidos = [n for n, e in self.params.items() if e != 'ok']
            if fallidos:
                print('[mision] AVISO: no se pudieron volcar los parametros de %s' % fallidos, flush=True)
            return
        self.suscripcion_ok = not self.suscritos_swarm_command()
        self.poses_iniciales = list(self.pose)
        print('[mision] Simulacion lista -> START', flush=True)
        self.t_start_pared = time.monotonic()
        self.t0_sim, self.t0_pared = self.t_sim, self.t_start_pared    # t = 0 en el START
        self.enviar(START)
        self.estado = 'REGISTRO'
        self.limite = time.monotonic() + CONFIRMAR_MAX_S

    def reaccionaron(self):
        """Robots que reaccionaron al START.

        Movimiento: robots que publicaron un comando DISTINTO de 0 (antes del START los patrones
        publican 0 continuamente, asi que un 0 no prueba nada). Votacion/combinado: robots que
        emitieron una opinion despues del START.
        """
        if self.obs is not None:     # algoritmos propios: publican estado solo cuando estan activos
            return self.obs.reaccionaron(self.t_start_pared)
        if self.a.votacion:
            return {r for r, (_, t) in self.opiniones.items() if t > self.t_start_pared}
        return set(self.movio)

    def comandos_perdidos(self, ahora):
        """Robots cuyo flujo de comandos se corto mas de PERDIDA_MAX_S despues del START.

        - cmd_vel (salida de la capa de proteccion): la publica siempre que el robot esta activo
          (reenvio, evasion o, si le faltan entradas, cero de seguridad) -> se vigila en todos.
        - drive_command (salida del patron): los patrones de movimiento y los algoritmos propios
          publican a >= 4 Hz; la votacion no publica; el combinado publica solo tras discutir, asi
          que se vigila desde que se vio el primero.
        """
        def viejo(t):
            return t is None or t < self.t_start_pared or ahora - t > PERDIDA_MAX_S
        falta = ['cmd_vel robot_%d' % i for i in range(self.n) if viejo(self.cmd_t[i])]
        if not self.a.votacion:
            for i in range(self.n):
                visto = self.drive_t[i] is not None and self.drive_t[i] > self.t_start_pared
                if (visto or self.a.subnodos == []) and viejo(self.drive_t[i]):
                    falta.append('drive_command robot_%d' % i)
        return falta

    def confirmar_start(self):
        """Primeros segundos de REGISTRO: comprobar que el patron reacciono al START."""
        reacc = self.reaccionaron()
        if len(reacc) >= self.n:
            self.confirmado = True
        elif time.monotonic() > self.limite:
            if reacc and self.obs is not None and self.obs.exige_todos():
                return self.pedir_fin('abortada', 4, 'solo %s de %d robots controlando tras el START: %s'
                                      % (len(reacc), self.n, sorted(set(range(self.n)) - reacc)))
            if reacc:
                # Algunos patrones dejan quietos a robots sin vecinos cerca (p. ej. Dispersion):
                # si al menos uno reacciono el patron SI esta activo; se anota quienes no.
                self.confirmado = True
                self.sin_reaccion = sorted(set(range(self.n)) - reacc)
            elif not self.reintento:
                self.reintento = True
                print('[mision] Ningun robot reacciono: reenviando START', flush=True)
                self.enviar(START)
                self.limite = time.monotonic() + CONFIRMAR_MAX_S
                return
            else:
                return self.pedir_fin('abortada', 4, 'ningun robot reacciono al START')
        if self.confirmado:
            if self.sin_reaccion:
                print('[mision] START activo en %d/%d robots (sin reaccion: %s). Registrando...'
                      % (self.n - len(self.sin_reaccion), self.n, self.sin_reaccion), flush=True)
            else:
                print('[mision] START confirmado en los %d robots. Registrando...' % self.n, flush=True)

    def paso_registro(self):
        ahora = time.monotonic()
        # Vigilancia (desde 2 s despues del START): reloj congelado o robot sin pose -> abortar
        vigilar = ahora - self.t_start_pared > 2.0
        if vigilar and ahora - self.t_sim_cambio > PERDIDA_MAX_S:
            return self.pedir_fin('abortada', 4, 'el reloj /clock dejo de avanzar')
        perdidos = [i for i, t in enumerate(self.pose_t) if vigilar and ahora - t > PERDIDA_MAX_S]
        if perdidos:
            return self.pedir_fin('abortada', 4, 'sin pose de los robots %s' % perdidos)
        sin_lidar = [i for i, t in enumerate(self.scan_t) if vigilar and ahora - t > PERDIDA_MAX_S]
        if sin_lidar:
            return self.pedir_fin('abortada', 4, 'sin LiDAR de los robots %s' % sin_lidar)
        sin_cmd = self.comandos_perdidos(ahora) if vigilar else []
        if sin_cmd:
            return self.pedir_fin('abortada', 4, 'sin comandos de: %s' % ', '.join(sin_cmd))
        if vigilar and self.obs is not None and self.confirmado:
            sin_estado = self.obs.sin_estado(ahora, PERDIDA_MAX_S)
            if sin_estado:
                return self.pedir_fin('abortada', 4, 'el algoritmo dejo de publicar estado en %s' % sin_estado)
        if not self.confirmado:
            self.confirmar_start()
            if self.fin_pedido is not None:
                return
        t = self.t_rel()
        if t < self.prox_muestra:
            return
        if t - self.prox_muestra > PERIODO_MUESTRA:      # se salto al menos una muestra
            self.huecos += 1
        self.prox_muestra = (int(t / PERIODO_MUESTRA) + 1) * PERIODO_MUESTRA
        self.muestras += 1
        xy = self.poses_frescas()
        for i in range(self.n):
            if xy[i] is not None:
                self.tray[i].append((xy[i][0], xy[i][1], t))     # con su tiempo: la grafica corta en huecos
                self.reg.fila(t, i, self.pose[i], self.drive[i], self.cmd[i])
        dmin, radio = metricas.distancia_minima(xy), metricas.radio_grupo(xy)
        mayoria = metricas.fraccion_mayoria(self.opiniones_frescas(), self.n)   # solo canal propio y recientes
        if dmin is not None:
            self.dmin_global = dmin if self.dmin_global is None else min(self.dmin_global, dmin)
        self.serie.append((t, dmin, radio, mayoria))
        self.pared_ultima = time.monotonic()
        extra_alg = self.obs.muestra(t) if self.obs is not None else None
        if len(self.serie) % 20 == 1:                     # una linea en vivo cada ~2 s
            linea = '[mision] t=%5.1f s  dist_min=%.2f m  radio_grupo=%.2f m' % (t, dmin or 0, radio or 0)
            if extra_alg is not None:
                linea += extra_alg                        # texto que arma el observador
            if self.a.votacion:
                ops = {r: o for r, (o, _) in sorted(self.opiniones.items())}
                linea += '  mayoria=%s %s' % ('-' if mayoria is None else '%.0f%%' % (100 * mayoria), ops)
            print(linea, flush=True)
        if t >= self.a.dur:
            self.pedir_fin('completa', 0)

    # ---------- cierre ----------
    def participacion(self):
        activos = sorted(self.reaccionaron()) if self.t_start_pared is not None else []
        sin = sorted(set(range(self.n)) - set(activos))
        return {'patron_suscrito_a_swarm_command_en_todos': self.suscripcion_ok,
                'robots_con_actividad_observada': activos, 'robots_sin_actividad_observada': sin,
                'participacion_observada_completa': not sin,
                'opiniones_recientes_al_final': len(self.opiniones_frescas()) if self.a.votacion else None}

    def detener_robots(self):
        """STOP y verificacion: cada robot debe reportar cmd_vel = 0 recibido DESPUES del STOP.

        Si en 5 s no ocurre, se publica velocidad 0 directo a cada /robot_i/cmd_vel (emergencia).
        Nota: esto acredita la ORDEN de parada (cmd_vel = 0), no mide la velocidad fisica.
        """
        t_stop = time.monotonic()
        self.enviar(STOP)
        while time.monotonic() < t_stop + 5.0:
            rclpy.spin_once(self, timeout_sec=0.1)
            if all(t is not None and t > t_stop and abs(c.linear.x) < 1e-3 and abs(c.angular.z) < 1e-3
                   for c, t in zip(self.cmd, self.cmd_t)):
                return 'confirmada'
        for pub in self.pub_cmd:
            pub.publish(Twist())
        return 'emergencia (cero publicado directo en cmd_vel)'

    def terminar(self, estado, codigo, motivo=''):
        """Se ejecuta UNA vez. Primero detiene y guarda datos; las graficas van al final."""
        if self.terminado:
            return codigo
        self.terminado = True
        # Participacion minima (el enunciado exige >= 3 robots): una corrida que termino por duracion
        # pero con menos de 3 robots con actividad observada NO se da por completa
        activos = len(self.participacion()['robots_con_actividad_observada'])
        if estado == 'completa' and self.start_enviado and activos < PARTICIPACION_MIN:
            estado, codigo = 'abortada', 4
            motivo = 'participacion insuficiente: solo %d robots con actividad observada (minimo %d)' % (
                activos, PARTICIPACION_MIN)
        # Duracion = ultima muestra registrada (antes de detener), no el instante del cierre
        t_fin = self.serie[-1][0] if self.serie else None
        pared = (self.pared_ultima - self.t0_pared) if self.serie else None
        parada = None
        try:
            if self.start_enviado:
                parada = self.detener_robots()
        finally:
            self.reg.cerrar()
            metricas_alg = None
            if self.obs is not None:
                try:
                    metricas_alg = self.obs.resumen(self.a.out)
                except Exception as e:                # no perder el resumen general por esto
                    metricas_alg = {'error': repr(e)}
            ultimo = self.serie[-1] if self.serie else (None, None, None, None)
            self.reg.resumen({
                'opcion': self.a.opcion, 'nodo': self.a.nodo, 'subnodos': self.a.subnodos,
                'robots': self.n, 'comando': self.a.comando, 'estado': estado, 'motivo': motivo,
                'parada': parada, 'version': registro.version_codigo(WORKSPACE),
                'parametros_volcados': self.params,
                'duracion_pedida_s': self.a.dur, 'duracion_registrada_sim_s': t_fin,
                'factor_tiempo_real': (t_fin / pared) if t_fin and pared else None,
                'primer_reloj_tras_s': getattr(self, 'primer_reloj_s', None),
                'pausas_reloj': self.pausas_reloj,
                'reloj_sim_en_start_s': self.t0_sim,      # valor absoluto de /clock al START
                'muestras': self.muestras, 'muestras_con_hueco': self.huecos,
                'frecuencia_muestreo_efectiva_hz': ((self.muestras - 1) / (t_fin - self.serie[0][0]))
                                                   if len(self.serie) > 1 and t_fin > self.serie[0][0] else None,
                'poses_iniciales': getattr(self, 'poses_iniciales', None),
                'start_confirmado_en_todos': self.confirmado and not self.sin_reaccion,
                'robots_sin_reaccion_inicial': self.sin_reaccion,
                # Participacion: separada del fin por duracion. "suscritos" = verificado en el grafo
                # ROS 2 antes del START; "con actividad" = se OBSERVO que actuaron (comando != 0 u opinion)
                'participacion': self.participacion(),
                'algoritmo': self.a.algoritmo or None, 'metricas_algoritmo': metricas_alg,
                'metricas': {
                    'distancia_minima_global_m': self.dmin_global,
                    'radio_grupo_inicial_m': self.serie[0][2] if self.serie else None,
                    'radio_grupo_final_m': ultimo[2],
                    'fraccion_mayoria_final': ultimo[3],
                    'contacto_probable': self.dmin_global is not None and self.dmin_global < 0.25,
                }})
            part = self.participacion()
            if self.start_enviado and not part['participacion_observada_completa']:
                print('[mision] AVISO: sin actividad observada en los robots %s (pueden haberse quedado '
                      'quietos legitimamente; ver "participacion" en resumen.json)'
                      % part['robots_sin_actividad_observada'], flush=True)
            print('[mision] %s%s. Resultados en %s' % (estado.upper(), (': ' + motivo) if motivo else '',
                                                      self.a.out), flush=True)
        try:
            import graficas                    # matplotlib solo se carga al final
            graficas.guardar(self.a.out, self.tray, self.serie, self.a.votacion)
            if self.obs is not None:
                self.obs.graficas(self.a.out)
        except Exception as e:                 # una grafica fallida no cambia el resultado
            print('[mision] aviso: no se pudieron generar las graficas: %s' % e, flush=True)
        return codigo


def main():
    ap = argparse.ArgumentParser(description='Supervisor y registrador de una corrida.')
    ap.add_argument('--opcion', required=True)
    ap.add_argument('--nodo', required=True, help='nodo del patron, p. ej. random_walk')
    ap.add_argument('--subnodos', default='', help='nodos auxiliares separados por coma (combinados)')
    ap.add_argument('--n', type=int, default=5)
    ap.add_argument('--dur', type=float, default=60.0, help='duracion en tiempo simulado [s]')
    ap.add_argument('--out', required=True)
    ap.add_argument('--votacion', action='store_true', help='confirmar START con opiniones')
    ap.add_argument('--canal', default='', help='topico de opiniones del patron (p. ej. /voting_broadcast)')
    ap.add_argument('--comando', default='', help='linea de comandos usada (para el resumen)')
    ap.add_argument('--algoritmo', default='', choices=['', 'formacion', 'rodeo'], help='algoritmo adicional')
    ap.add_argument('--lider', type=int, default=2, help='robot lider (formacion)')
    a = ap.parse_args()
    a.subnodos = [s for s in a.subnodos.split(',') if s]

    rclpy.init()
    nodo = Mision(a)

    # Ctrl+C: en Foxy, rclpy.init() instala un manejador que APAGA ROS de inmediato y ya no se
    # podria publicar STOP. Lo reemplazamos: solo pedimos terminar y se cierra en orden.
    def al_ctrl_c(_sig, _frame):
        print('\n[mision] Ctrl+C recibido: deteniendo robots...', flush=True)
        nodo.pedir_fin('interrumpida', 130, 'Ctrl+C')
    signal.signal(signal.SIGINT, al_ctrl_c)
    signal.signal(signal.SIGTERM, al_ctrl_c)

    codigo = 4
    try:
        while rclpy.ok() and nodo.fin_pedido is None:
            rclpy.spin_once(nodo, timeout_sec=0.05)
        codigo = nodo.terminar(*(nodo.fin_pedido or ('interrumpida', 130, 'ROS se apago')))
    except Exception as e:                     # cualquier error inesperado: cerrar en orden igual
        print('[mision] ERROR inesperado: %r' % e, flush=True)
        nodo.terminar('abortada', 4, 'excepcion: %r' % e)
    finally:
        nodo.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass
    sys.exit(codigo)


if __name__ == '__main__':
    main()
