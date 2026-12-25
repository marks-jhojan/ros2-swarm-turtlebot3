"""
poses_equipo.py — Comunicacion de poses entre robots (la usan los algoritmos adicionales).

Cada robot:
  1. toma SU pose de /ground_truth (localizacion externa de la simulacion, como un sistema
     de captura de movimiento; se busca su modelo por nombre 'robot_i'),
  2. la PUBLICA a 10 Hz en /robot_i/pose_equipo (geometry_msgs/PoseStamped, marco 'world'),
  3. se SUSCRIBE a /robot_j/pose_equipo de todos los demas y guarda la ultima pose de cada uno
     junto con la hora (simulada) en que llego.

Asi la coordinacion usa informacion que los robots se envian entre si (topicos ROS 2),
no informacion global leida directamente por cada uno.
"""
import math

from geometry_msgs.msg import PoseStamped
from rclpy.qos import qos_profile_sensor_data
from communication_interfaces.msg import ModelStatesStamped


def yaw(q):
    """Rumbo (giro alrededor de z) a partir de un cuaternion."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class PosesEquipo:

    def __init__(self, nodo, n_robots, mi_id, periodo_publicacion=0.1):
        self.nodo, self.n, self.mi_id = nodo, n_robots, mi_id
        self.pose = [None] * n_robots            # (x, y, yaw) de cada robot
        self.t = [None] * n_robots               # hora (simulada) de llegada
        self.mia = None                          # ultima pose propia de /ground_truth
        self.mia_t = None                        # cuando se MIDIO (para no republicar poses viejas)
        self.edad_max = 0.5                      # [s] el patron puede cambiarlo
        nodo.create_subscription(ModelStatesStamped, '/ground_truth', self.al_ground_truth,
                                 qos_profile_sensor_data)
        self.pub = nodo.create_publisher(PoseStamped, '/robot_%d/pose_equipo' % mi_id, 10)
        for j in range(n_robots):
            nodo.create_subscription(PoseStamped, '/robot_%d/pose_equipo' % j, self.al_vecino(j), 10)
        nodo.create_timer(periodo_publicacion, self.publicar)

    def ahora(self):
        return self.nodo.get_clock().now().nanoseconds * 1e-9

    def al_ground_truth(self, msg):
        nombre = 'robot_%d' % self.mi_id
        if nombre in msg.name:
            self.mia = msg.pose[msg.name.index(nombre)]
            self.mia_t = self.nodo.get_clock().now()

    def publicar(self):
        if self.mia is None:
            return
        edad = (self.nodo.get_clock().now() - self.mia_t).nanoseconds * 1e-9
        if not 0.0 <= edad <= self.edad_max:     # medicion vieja: no se reenvia como si fuera nueva
            return
        m = PoseStamped()
        m.header.stamp = self.mia_t.to_msg()     # sello = hora de la MEDICION, no del envio
        m.header.frame_id = 'world'
        m.pose = self.mia
        self.pub.publish(m)

    def al_vecino(self, j):
        def cb(msg):
            p = msg.pose
            pose = (p.position.x, p.position.y, yaw(p.orientation))
            if all(math.isfinite(x) for x in pose):
                self.pose[j] = pose
                self.t[j] = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9   # hora de la medicion
        return cb

    def olvidar(self):
        """Borra todo lo recibido (p. ej. si la simulacion se reinicio)."""
        self.pose, self.t = [None] * self.n, [None] * self.n
        self.mia = self.mia_t = None

    def frescas(self, edad_max):
        """{robot: (x, y, yaw)} con poses MEDIDAS hace entre 0 y edad_max segundos."""
        ahora = self.ahora()
        return {j: (self.pose[j] if self.t[j] is not None and 0.0 <= ahora - self.t[j] <= edad_max else None)
                for j in range(self.n)}
