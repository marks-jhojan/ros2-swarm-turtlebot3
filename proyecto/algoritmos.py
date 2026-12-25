"""
algoritmos.py — Observadores de los algoritmos adicionales (los usa mision.py).

Un observador escucha el topico de estado que publica cada robot, guarda los datos en
estado.csv y al final calcula las metricas del algoritmo. mision.py no necesita saber
nada de formaciones ni de rodeos: solo llama a muestra(), reaccionaron(), resumen() y graficas().

  ObservadorFormacion  <- /robot_i/formacion_estado (JSON publicado por formacion_lider_pattern)
  ObservadorRodeo      <- /robot_i/rodeo_estado     (JSON publicado por rodeo_pattern)
Lo comun a ambos (recepcion, validez, vigilancia) esta en la clase base Observador.
"""
import csv
import json
import os
import time

from std_msgs.msg import String

import metricas


class Observador:
    """Parte comun: guarda el ultimo estado de cada robot y cuando llego el ultimo VALIDO.

    Un estado con 'aviso' significa que el robot NO esta controlando (le faltan poses, dt
    invalido...): publica velocidad 0. No cuenta como estado valido.
    """
    TOPICO = ''
    VIGENCIA_S = 1.0                     # un estado mas viejo no cuenta para las metricas

    def __init__(self, nodo, n, carpeta):
        self.n = n
        self.ultimo = {}                     # robot -> (estado dict, instante de pared)
        self.ultimo_valido = {}              # robot -> instante del ultimo estado SIN aviso (controlando)
        self.avisos = {}                     # robot -> cantidad de estados con aviso (sin control)
        self.muestras_incompletas = 0        # instantes sin estado vigente de algun robot
        self.f = open(os.path.join(carpeta, 'estado.csv'), 'w', newline='')
        self.w = csv.writer(self.f)
        self.w.writerow(self.COLUMNAS)
        self.t_rel = nodo.t_rel
        for i in range(n):
            nodo.create_subscription(String, '/robot_%d/%s' % (i, self.TOPICO), self.al_estado(i), 20)

    def al_estado(self, i):
        def cb(msg):
            est = json.loads(msg.data)
            self.ultimo[i] = (est, time.monotonic())
            if 'aviso' in est:
                self.avisos[i] = self.avisos.get(i, 0) + 1
            else:
                self.ultimo_valido[i] = time.monotonic()
            t = self.t_rel()
            if t is not None:
                self.registrar(i, t, est)
        return cb

    def reaccionaron(self, desde):
        """Robots con un estado VALIDO (controlando, sin aviso) despues del START."""
        return {i for i, (est, t) in self.ultimo.items() if t > desde and 'aviso' not in est}

    def sin_estado(self, ahora, limite):
        """Robots sin un estado VALIDO en 'limite' segundos: no llega telemetria o el robot no
        esta controlando (p. ej. le faltan poses y publica avisos con velocidad 0)."""
        return [i for i in range(self.n) if i not in self.ultimo_valido or ahora - self.ultimo_valido[i] > limite]

    def exige_todos(self):
        """En los algoritmos propios los 5 robots deben estar controlando para dar el START por bueno."""
        return True

    def vigentes(self, ids):
        """Ultimo estado de cada robot de 'ids' si tiene menos de VIGENCIA_S; si falta uno -> None."""
        ahora = time.monotonic()
        est = [self.ultimo[i][0] for i in ids if i in self.ultimo and ahora - self.ultimo[i][1] <= self.VIGENCIA_S]
        if len(est) < len(ids):
            self.muestras_incompletas += 1
            return None
        return est


class ObservadorFormacion(Observador):

    TOPICO = 'formacion_estado'
    COLUMNAS = ['t_sim', 'robot', 't_patron', 'fase', 'qx', 'qy', 'ex', 'ey', 'zx', 'zy', 'ux', 'uy',
                'v', 'w', 'limitado', 'proteccion', 'aviso']

    def __init__(self, nodo, n, lider, carpeta):
        self.lider = lider
        self.serie = []                      # (t, fase, E, [q_x de cada seguidor])
        self.n_limitado = self.n_proteccion = self.n_ciclos = 0
        self.q_max_robot = 0.0               # max_t max_i |q_i| (peor robot en el peor instante)
        super().__init__(nodo, n, carpeta)

    def registrar(self, i, t, est):
        q, e, z, u = (est.get(k, [None, None]) for k in ('q', 'e', 'z', 'u'))
        self.w.writerow(['%.4f' % t, i, est.get('t'), est.get('fase'), q[0], q[1], e[0], e[1], z[0], z[1],
                         u[0], u[1], est.get('v'), est.get('w'), est.get('limitado'),
                         est.get('proteccion'), est.get('aviso', '')])
        if i != self.lider and 'e' in est:
            self.n_ciclos += 1
            self.n_limitado += bool(est.get('limitado'))
            self.n_proteccion += bool(est.get('proteccion'))
            if q[0] is not None:
                self.q_max_robot = max(self.q_max_robot, metricas.norma2(q))

    def muestra(self, t):
        """Error de formacion E(t) = promedio de |q_i| de los seguidores (cada 0.1 s)."""
        est = self.vigentes(self.seguidores())
        qs = None if est is None else [e.get('q') for e in est]
        if qs is None or any(q is None for q in qs):
            if qs is not None:
                self.muestras_incompletas += 1
            return None
        fase = self.ultimo.get(self.lider, ({}, 0))[0].get('fase')
        E = sum(metricas.norma2(q) for q in qs) / len(qs)
        # t y E se guardan YA redondeados como en el CSV: asi resumen.json y comparar.py calculan
        # las metricas con exactamente los mismos numeros (un redondeo distinto cerca de un umbral
        # podria cambiar un "sostenido 3 s")
        t, E = float('%.4f' % t), float('%.4f' % E)
        self.serie.append((t, fase, E, [q[0] for q in qs]))
        return '  fase=%-8s E=%.3f m' % (fase, E)              # texto para la linea en vivo

    def seguidores(self):
        return [i for i in range(self.n) if i != self.lider]

    def resumen(self, carpeta):
        """Cierra estado.csv, guarda la serie E(t) y devuelve las metricas del algoritmo."""
        self.f.close()
        with open(os.path.join(carpeta, 'formacion_serie.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t_sim', 'fase', 'E'] + ['qx_robot_%d' % i for i in self.seguidores()])
            for t, fase, E, qx in self.serie:
                w.writerow(['%.4f' % t, fase, '%.4f' % E] + ['%.4f' % x for x in qx])
        res = metricas.metricas_formacion(self.serie, self.n_limitado, self.n_proteccion, self.n_ciclos)
        res['error_maximo_un_robot_m'] = self.q_max_robot
        res['muestras_incompletas'] = self.muestras_incompletas
        res['estados_con_aviso'] = self.avisos
        return res

    def graficas(self, carpeta):
        import graficas
        graficas.formacion(carpeta, self.serie, self.seguidores())


class ObservadorRodeo(Observador):

    TOPICO = 'rodeo_estado'
    COLUMNAS = ['t_sim', 'robot', 't_patron', 'x', 'y', 'r', 'phi', 'g_delante', 'g_detras', 'siguiente',
                'anterior', 'v_r', 'v_t', 'ux', 'uy', 'v', 'w', 'limitado', 'proteccion', 'aviso']

    def __init__(self, nodo, n, carpeta):
        self.serie = []                      # (t, [r_i], [phi_i], [(x_i, y_i)])
        self.radio = None                    # R y el centro c los informa cada robot en su estado
        self.centro = None
        self.n_limitado = self.n_proteccion = self.n_ciclos = 0
        super().__init__(nodo, n, carpeta)

    def registrar(self, i, t, est):
        p, u = est.get('p', [None, None]), est.get('u', [None, None])
        self.w.writerow(['%.4f' % t, i, est.get('t'), p[0], p[1]] +
                        [est.get(k) for k in ('r', 'phi', 'g_delante', 'g_detras', 'siguiente', 'anterior',
                                              'v_r', 'v_t')] +
                        [u[0], u[1], est.get('v'), est.get('w'), est.get('limitado'), est.get('proteccion'),
                         est.get('aviso', '')])
        self.radio = est.get('R', self.radio)
        self.centro = est.get('c', self.centro)
        if 'r' in est:
            self.n_ciclos += 1
            self.n_limitado += bool(est.get('limitado'))
            self.n_proteccion += bool(est.get('proteccion'))

    def muestra(self, t):
        """Error radial medio y desuniformidad angular de los 5 robots (cada 0.1 s)."""
        est = self.vigentes(range(self.n))
        if est is None or self.radio is None or any('r' not in e for e in est):
            if est is not None:
                self.muestras_incompletas += 1
            return None
        rs, phis = [e['r'] for e in est], [e['phi'] for e in est]
        t = float('%.4f' % t)                    # igual que en el CSV (ver ObservadorFormacion.muestra)
        self.serie.append((t, rs, phis, [tuple(e['p']) for e in est]))
        return '  error_radial=%.3f m  desuniformidad=%.3f rad' % (
            sum(abs(r - self.radio) for r in rs) / len(rs), metricas.desuniformidad(phis))

    def resumen(self, carpeta):
        """Cierra estado.csv, guarda la serie y devuelve las metricas del rodeo."""
        self.f.close()
        with open(os.path.join(carpeta, 'rodeo_serie.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t_sim', 'error_radial', 'desuniformidad'] + ['r_robot_%d' % i for i in range(self.n)] +
                       ['phi_robot_%d' % i for i in range(self.n)])
            for t, rs, phis, _ in self.serie:
                w.writerow(['%.4f' % t, '%.4f' % (sum(abs(r - self.radio) for r in rs) / len(rs)),
                            '%.4f' % metricas.desuniformidad(phis)] + ['%.4f' % x for x in rs + phis])
        res = metricas.metricas_rodeo([(t, rs, ph) for t, rs, ph, _ in self.serie], self.radio,
                                      self.n_limitado, self.n_proteccion, self.n_ciclos)
        res['radio_deseado_m'] = self.radio
        res['centro_m'] = self.centro
        res['muestras_incompletas'] = self.muestras_incompletas
        res['estados_con_aviso'] = self.avisos
        return res

    def graficas(self, carpeta):
        import graficas
        graficas.rodeo(carpeta, self.serie, self.radio, self.centro)
