#!/usr/bin/env python3
"""
formacion_lider_pattern.py — ALGORITMO ADICIONAL 1: Formacion con lider + control P / PI.

Reposicionar robots a mano durante una corrida NO esta soportado: hay que detener y relanzar.

Idea: el lider (robot_2) avanza en linea recta; los otros 4 forman una V detras de el.
Cada seguidor solo usa la pose de sus VECINOS en un grafo (consenso de desplazamientos):

    q_i = p_i - p_L - d_i                       error geometrico (respecto a su puesto)
    e_i = sum_j (q_i - q_j) + b_i q_i           error de consenso (vecinos + lider si b_i = 1)
    u_i = -kp e_i - ki * integral(e_i)          ley de control (P si ki = 0, PI si ki > 0)
    (v, w) = a_uniciclo(u_i)                    capa comun: orientar y avanzar

Las ecuaciones estan en leyes.py; este archivo solo conecta ROS con esas ecuaciones.

Topicos (por robot i):
  sub /ground_truth, /robot_j/pose_equipo (poses_equipo.py) | pub /robot_i/pose_equipo
  sub /robot_i/proteccion_activa (Bool: la capa de proteccion esta esquivando)
  pub /robot_i/drive_command (Twist -> hardware_protection_layer -> cmd_vel)
  pub /robot_i/formacion_estado (String JSON: fase, q, e, z, u, v, w, limitado) para mision.py
Parametros: config/burger/movement_pattern/coordination/formacion_lider_pattern.yaml
"""
import json

from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, String

from ros2swarm.movement_pattern.movement_pattern import MovementPattern
from ros2swarm.movement_pattern.coordination import leyes
from ros2swarm.movement_pattern.coordination.poses_equipo import PosesEquipo
from ros2swarm.utils import setup_node


class FormacionLider(MovementPattern):

    def __init__(self):
        super().__init__('formacion_lider_pattern')
        self.declare_parameters(namespace='', parameters=[
            ('formacion_n_robots', 5), ('formacion_lider', 2),
            ('formacion_desplazamientos', [0.0]),   # [dx0, dy0, dx1, dy1, ...] por robot
            ('formacion_vecinos', ''),              # aristas "1-3,1-0,3-4"
            ('formacion_anclados', ''),             # robots que ven al lider "1,3"
            ('formacion_kp', 0.5), ('formacion_ki', 0.1), ('formacion_z_max', 2.0),
            ('formacion_k_w', 1.5), ('formacion_v_max', 0.2), ('formacion_w_max', 1.5),
            ('formacion_v_lider', 0.12), ('formacion_t_formar', 15.0), ('formacion_t_avanzar', 45.0),
            ('formacion_periodo', 0.1), ('formacion_pose_edad_max', 0.5), ('formacion_u_min', 0.02),
        ])
        p = lambda nombre: self.get_parameter(nombre).value      # noqa: E731
        self.n, self.lider = p('formacion_n_robots'), p('formacion_lider')
        self.mi_id = int(self.get_namespace().strip('/').split('_')[-1])     # '/robot_3' -> 3
        lista = p('formacion_desplazamientos')
        self.d = {j: (lista[2 * j], lista[2 * j + 1]) for j in range(self.n)}
        self.vecinos = {j: [] for j in range(self.n)}
        for arista in filter(None, p('formacion_vecinos').split(',')):       # grafo no dirigido
            a, b = (int(x) for x in arista.split('-'))
            self.vecinos[a].append(b)
            self.vecinos[b].append(a)
        self.anclados = [int(x) for x in filter(None, p('formacion_anclados').split(','))]
        self.k_w, self.v_max, self.w_max = p('formacion_k_w'), p('formacion_v_max'), p('formacion_w_max')
        self.v_lider, self.t_formar, self.t_avanzar = (p('formacion_v_lider'), p('formacion_t_formar'),
                                                       p('formacion_t_avanzar'))
        self.edad_max = p('formacion_pose_edad_max')
        self.u_min = p('formacion_u_min')        # zona muerta: |u| menor -> quieto
        self.control = leyes.ControlPI(p('formacion_kp'), p('formacion_ki'), p('formacion_z_max'))

        self.poses = PosesEquipo(self, self.n, self.mi_id)
        self.poses.edad_max = self.edad_max
        self.proteccion_t = None                 # ultima vez que la capa de proteccion actuo
        self.create_subscription(Bool, self.get_namespace() + '/proteccion_activa', self.al_proteccion, 10)
        self.pub_estado = self.create_publisher(String, self.get_namespace() + '/formacion_estado', 10)
        self.t_inicio = self.t_anterior = None
        self.limitado = False
        self.create_timer(p('formacion_periodo'), self.swarm_command_controlled_timer(self.ciclo))
        rol = 'LIDER' if self.mi_id == self.lider else 'seguidor (puesto %s)' % (self.d[self.mi_id],)
        self.get_logger().info('robot_%d: %s | kp=%.2f ki=%.2f' % (self.mi_id, rol, self.control.kp,
                                                                  self.control.ki))

    def ahora(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def al_proteccion(self, msg):
        if msg.data:
            self.proteccion_t = self.ahora()

    def swarm_command_false_case(self):
        """Sin START: quieto y todo reiniciado (el siguiente START empieza desde cero)."""
        self.command_publisher.publish(Twist())
        self.t_inicio = self.t_anterior = None
        self.control.reiniciar()

    def ciclo(self):
        ahora = self.ahora()
        if self.t_anterior is not None and ahora < self.t_anterior:
            self.t_inicio = None                 # el reloj retrocedio (simulacion reiniciada)
            self.poses.olvidar()
        if self.t_inicio is None:                # primer ciclo tras START (o tras un reinicio)
            self.t_inicio = self.t_anterior = ahora
            self.control.reiniciar()
            self.limitado = False
            self.proteccion_t = None
            self.command_publisher.publish(Twist())
            return
        dt = ahora - self.t_anterior
        self.t_anterior = ahora
        t = ahora - self.t_inicio
        fase = leyes.fase_lider(t, self.t_formar, self.t_avanzar)
        poses = self.poses.frescas(self.edad_max)
        yo = poses[self.mi_id]
        estado = {'id': self.mi_id, 't': round(t, 2), 'fase': fase}

        if yo is None or not 0.0 < dt <= 0.5:    # sin pose propia o paso de tiempo invalido: quieto
            self.command_publisher.publish(Twist())
            estado['aviso'] = 'sin pose propia' if yo is None else 'dt invalido %.2f' % dt
            return self.pub_estado.publish(String(data=json.dumps(estado)))

        if self.mi_id == self.lider:             # ---- LIDER ----
            v, w = leyes.ley_lider(fase, yo[2], self.v_lider, self.k_w, self.w_max)
        else:                                    # ---- SEGUIDOR ----
            xy = {j: None if pj is None else (pj[0], pj[1]) for j, pj in poses.items()}
            errores = leyes.error_formacion(self.mi_id, xy, self.d, self.vecinos, self.anclados, self.lider)
            if errores is None:                  # falta la pose de un vecino o del lider
                self.command_publisher.publish(Twist())
                estado['aviso'] = 'falta pose de vecino o lider'
                return self.pub_estado.publish(String(data=json.dumps(estado)))
            q, e = errores
            proteccion = self.proteccion_t is not None and ahora - self.proteccion_t < 0.3
            # Anti-windup en dos pasos: con el integral actual, ¿el robot quedaria limitado?
            u0 = self.control.salida(e)
            _, _, limitado0 = leyes.a_uniciclo(u0, yo[2], self.k_w, self.v_max, self.w_max, self.u_min)
            self.control.integrar(e, dt, limitado0 or proteccion)
            u = self.control.salida(e)
            v, w, self.limitado = leyes.a_uniciclo(u, yo[2], self.k_w, self.v_max, self.w_max, self.u_min)
            estado.update({'e': [round(e[0], 4), round(e[1], 4)],
                           'z': [round(z, 4) for z in self.control.z], 'u': [round(u[0], 4), round(u[1], 4)],
                           'limitado': self.limitado, 'proteccion': proteccion})
            if q is not None:                    # q solo se conoce si llega la pose del lider
                estado['q'] = [round(q[0], 4), round(q[1], 4)]

        cmd = Twist()
        cmd.linear.x, cmd.angular.z = v, w
        self.command_publisher.publish(cmd)
        estado.update({'v': round(v, 4), 'w': round(w, 4)})
        self.pub_estado.publish(String(data=json.dumps(estado)))


def main(args=None):
    setup_node.init_and_spin(args, FormacionLider)


if __name__ == '__main__':
    main()
