#!/usr/bin/env python3
"""
rodeo_pattern.py — ALGORITMO ADICIONAL 2: Contencion y rodeo de un objetivo fijo.

Reposicionar robots a mano durante una corrida NO esta soportado: hay que detener y relanzar.

Idea: los 5 robots rodean el objetivo c en un circulo de radio R, repartidos uniformemente y
girando juntos. No hay lider ni puestos asignados: cada robot mira donde estan los demas en el
anillo y ajusta su velocidad.

    r_i, phi_i = distancia y angulo del robot i respecto a c
    g_i, g_i-  = hueco angular delante / detras de i en el anillo (ordenado por phi)
    v_r = -k_r (r_i - R)                                  control P del radio
    v_t = omega0 R + (k_phi/2)(g_i - g_i-)                giro comun + consenso de huecos
    u_i = v_r e_r + v_t e_phi    ->   (v, w) = a_uniciclo(u_i)

Las ecuaciones estan en leyes_rodeo.py; este archivo solo conecta ROS con esas ecuaciones.
Informacion usada: la pose de LOS 5 robots (para ordenar el anillo) -> requiere comunicacion
con todo el equipo. Si falta una pose fresca el robot se detiene.

Topicos (por robot i):
  sub /ground_truth, /robot_j/pose_equipo (poses_equipo.py) | pub /robot_i/pose_equipo
  sub /robot_i/proteccion_activa (Bool: la capa de proteccion esta esquivando)
  pub /robot_i/drive_command (Twist -> hardware_protection_layer -> cmd_vel)
  pub /robot_i/rodeo_estado (String JSON: r, phi, huecos, v_r, v_t, u, v, w, limitado) para mision.py
Parametros: config/burger/movement_pattern/coordination/rodeo_pattern.yaml
"""
import json

from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, String

from ros2swarm.movement_pattern.movement_pattern import MovementPattern
from ros2swarm.movement_pattern.coordination import leyes, leyes_rodeo
from ros2swarm.movement_pattern.coordination.poses_equipo import PosesEquipo
from ros2swarm.utils import setup_node


class Rodeo(MovementPattern):

    def __init__(self):
        super().__init__('rodeo_pattern')
        self.declare_parameters(namespace='', parameters=[
            ('rodeo_n_robots', 5), ('rodeo_centro', [3.0, 0.0]), ('rodeo_radio', 1.2),
            ('rodeo_k_r', 0.6), ('rodeo_k_phi', 0.4), ('rodeo_omega0', 0.05),
            ('rodeo_k_w', 1.5), ('rodeo_v_max', 0.2), ('rodeo_w_max', 1.5), ('rodeo_u_min', 0.02),
            ('rodeo_periodo', 0.1), ('rodeo_pose_edad_max', 0.5),
        ])
        p = lambda nombre: self.get_parameter(nombre).value      # noqa: E731
        self.n = p('rodeo_n_robots')
        self.c = tuple(p('rodeo_centro'))
        self.R, self.k_r, self.k_phi, self.omega0 = p('rodeo_radio'), p('rodeo_k_r'), p('rodeo_k_phi'), p('rodeo_omega0')
        self.k_w, self.v_max, self.w_max, self.u_min = p('rodeo_k_w'), p('rodeo_v_max'), p('rodeo_w_max'), p('rodeo_u_min')
        self.edad_max = p('rodeo_pose_edad_max')
        self.mi_id = int(self.get_namespace().strip('/').split('_')[-1])     # '/robot_3' -> 3

        self.poses = PosesEquipo(self, self.n, self.mi_id)
        self.poses.edad_max = self.edad_max
        self.angulos_previos = {}                # phi de cada robot en el ciclo anterior (caso r ~ 0)
        self.proteccion_t = None                 # ultima vez que la capa de proteccion actuo
        self.create_subscription(Bool, self.get_namespace() + '/proteccion_activa', self.al_proteccion, 10)
        self.pub_estado = self.create_publisher(String, self.get_namespace() + '/rodeo_estado', 10)
        self.t_inicio = self.t_anterior = None
        self.create_timer(p('rodeo_periodo'), self.swarm_command_controlled_timer(self.ciclo))
        self.get_logger().info('robot_%d: rodeo de c=(%.2f, %.2f), R=%.2f | k_r=%.2f k_phi=%.2f omega0=%.3f'
                               % (self.mi_id, self.c[0], self.c[1], self.R, self.k_r, self.k_phi, self.omega0))

    def ahora(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def al_proteccion(self, msg):
        if msg.data:
            self.proteccion_t = self.ahora()

    def reiniciar(self):
        self.t_inicio = self.t_anterior = None
        self.angulos_previos = {}
        self.proteccion_t = None

    def swarm_command_false_case(self):
        """Sin START: quieto y todo reiniciado (el siguiente START empieza desde cero)."""
        self.command_publisher.publish(Twist())
        self.reiniciar()

    def ciclo(self):
        ahora = self.ahora()
        if self.t_anterior is not None and ahora < self.t_anterior:
            self.reiniciar()                     # el reloj retrocedio (simulacion reiniciada)
            self.poses.olvidar()
        if self.t_inicio is None:                # primer ciclo tras START (o tras un reinicio)
            self.t_inicio = self.t_anterior = ahora
            self.command_publisher.publish(Twist())
            return
        dt = ahora - self.t_anterior
        self.t_anterior = ahora
        estado = {'id': self.mi_id, 't': round(ahora - self.t_inicio, 2), 'R': self.R, 'c': list(self.c)}

        poses = self.poses.frescas(self.edad_max)
        faltan = [j for j, pj in poses.items() if pj is None]
        if faltan or not 0.0 < dt <= 0.5:        # el anillo necesita a TODOS; dt invalido: quieto
            self.command_publisher.publish(Twist())
            estado['aviso'] = ('falta pose de %s' % faltan) if faltan else 'dt invalido %.2f' % dt
            return self.pub_estado.publish(String(data=json.dumps(estado)))

        # 1) donde esta cada robot en el anillo y cuanto hueco tiene delante / detras
        xy = {j: (pj[0], pj[1]) for j, pj in poses.items()}
        radios, angulos = leyes_rodeo.angulos_equipo(xy, self.c, self.angulos_previos, self.n)
        self.angulos_previos = angulos
        delante, detras, siguiente, anterior = leyes_rodeo.espacios_anillo(angulos)[self.mi_id]
        r, phi = radios[self.mi_id], angulos[self.mi_id]

        # 2) ley de control -> vector deseado u
        salida = leyes_rodeo.ley_rodeo(r, phi, delante, detras, self.R, self.k_r, self.k_phi, self.omega0)
        if salida is None:                       # NaN/inf: quieto
            self.command_publisher.publish(Twist())
            estado['aviso'] = 'valor no finito'
            return self.pub_estado.publish(String(data=json.dumps(estado)))
        u, v_r, v_t = salida

        # 3) capa comun: orientar el uniciclo hacia u
        yo = poses[self.mi_id]
        v, w, limitado = leyes.a_uniciclo(u, yo[2], self.k_w, self.v_max, self.w_max, self.u_min)
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = v, w
        self.command_publisher.publish(cmd)

        proteccion = self.proteccion_t is not None and ahora - self.proteccion_t < 0.3
        estado.update({'p': [round(yo[0], 4), round(yo[1], 4)], 'r': round(r, 4), 'phi': round(phi, 4),
                       'g_delante': round(delante, 4), 'g_detras': round(detras, 4),
                       'siguiente': siguiente, 'anterior': anterior,
                       'v_r': round(v_r, 4), 'v_t': round(v_t, 4), 'u': [round(u[0], 4), round(u[1], 4)],
                       'v': round(v, 4), 'w': round(w, 4), 'limitado': limitado, 'proteccion': proteccion})
        self.pub_estado.publish(String(data=json.dumps(estado)))


def main(args=None):
    setup_node.init_and_spin(args, Rodeo)


if __name__ == '__main__':
    main()
