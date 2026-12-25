#!/usr/bin/env python3
#    Copyright 2020 Marian Begemann
#
#    Licensed under the Apache License, Version 2.0 (the "License");
#    you may not use this file except in compliance with the License.
#    You may obtain a copy of the License at
#
#        http://www.apache.org/licenses/LICENSE-2.0
#
#    Unless required by applicable law or agreed to in writing, software
#    distributed under the License is distributed on an "AS IS" BASIS,
#    WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
#    See the License for the specific language governing permissions and
#    limitations under the License.
#
# ----------------------------------------------------------------------------------------------
# CAPA DE PROTECCION (archivo de ROS2swarm MODIFICADO; cambios marcados [Proyecto Final RAV]).
# Recibe el comando del patron (/robot_i/drive_command) y el LiDAR (/robot_i/range_data) y publica
# /robot_i/cmd_vel. Si hay un obstaculo demasiado cerca reemplaza el comando para esquivarlo.
# Cambios: velocidad cero sin START o tras STOP; cero de seguridad si deja de llegar el comando o
# el LiDAR por mas de 1 s; publica /robot_i/proteccion_activa cuando esta esquivando.
# Parametros: hardware_protection_layer.yaml (config/burger/)
# ----------------------------------------------------------------------------------------------
import time

from rclpy.node import Node
from geometry_msgs.msg import Twist
from ros2swarm.abstract_pattern import AbstractPattern
from ros2swarm.utils import setup_node
from communication_interfaces.msg import RangeData
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool
from ros2swarm.utils.scan_calculation_functions import ScanCalculationFunctions


class HardwareProtectionLayer(AbstractPattern):
    """
    Protects the robot from crashing into obstacles.

    pattern_node >> HardwareProtectionLayer >> publish twist message

    This is performed by listening to the self.get_namespace()/drive_command topic and
    publishing the message or an adjusted one in the case of
    obstacles to self.get_namespace()/cmd_vel
    """

    def __init__(self):
        """Initialize the node."""
        super().__init__('hardware_protection_layer')

        self.declare_parameters(
            namespace='',
            parameters=[
                ('hardware_protection_layer_max_range', 0.0),
                ('hardware_protection_layer_min_range', 0.0),
                ('hardware_protection_layer_front_attraction', 0.0),
                ('hardware_protection_layer_threshold', 0),
                ('max_translational_velocity', 0.0),
                ('max_rotational_velocity', 0.0)
            ])

        self.command_subscription = self.create_subscription(
            Twist,
            self.get_namespace() + '/drive_command',
            self.swarm_command_controlled(self.command_callback),
            10)

        self.current_angles = None
        self.current_ranges = None
        
        self.range_data_subscription = self.create_subscription(
            RangeData,
            self.get_namespace() + '/range_data',
            self.swarm_command_controlled(self.range_data_callback),
            qos_profile=qos_profile_sensor_data
        )

        self.publisher_cmd_vel = self.create_publisher(Twist,
                                                       self.get_namespace() + '/cmd_vel',
                                                       10)
        # [Proyecto Final RAV] avisa cuando esta capa REEMPLAZA el comando del patron (esquivando):
        # el control PI lo usa para no acumular error mientras no tiene el mando (anti-windup)
        self.publisher_proteccion = self.create_publisher(Bool, self.get_namespace() + '/proteccion_activa', 10)
        # [Proyecto Final RAV] Vigilancia autonoma de entradas: con START activo, si deja de llegar
        # drive_command (del patron) o range_data (del LiDAR) durante mas de ENTRADA_MAX_S, publica
        # velocidad cero en vez de conservar la ultima orden. Los patrones de votacion no publican
        # drive_command: sus robots reciben cero, que es lo correcto (no se mueven).
        self.ultimo_drive = self.ultimo_rango = None      # reloj de pared (time.monotonic)
        self.entradas_perdidas = False
        self.create_timer(0.25, self.vigilar_entradas)

        self.param_max_range = float(self.get_parameter(
            "hardware_protection_layer_max_range").get_parameter_value().double_value)
        self.param_min_range = self.get_parameter(
            "hardware_protection_layer_min_range").get_parameter_value().double_value
        self.param_front_attraction = self.get_parameter(
            "hardware_protection_layer_front_attraction").get_parameter_value().double_value
        self.param_threshold = self.get_parameter(
            "hardware_protection_layer_threshold").get_parameter_value().integer_value
        self.param_max_translational_velocity = self.get_parameter(
            "max_translational_velocity").get_parameter_value().double_value
        self.param_max_rotational_velocity = self.get_parameter(
            "max_rotational_velocity").get_parameter_value().double_value

    def swarm_command_false_case(self):
        """
        [Proyecto Final RAV] Sin START (o despues de STOP) se publica velocidad cero.

        Defecto encontrado en el ROS2swarm original: esta capa hereda de AbstractPattern,
        cuyo swarm_command_false_case() no hace nada. Tras STOP deja de reenviar comandos
        y el robot sigue moviendose con el ultimo cmd_vel recibido.
        """
        self.publisher_cmd_vel.publish(Twist())

    def swarm_command_callback(self, msg):
        """
        [Proyecto Final RAV] Ademas de cambiar la bandera START/STOP (clase base), al recibir
        STOP publica velocidad cero de inmediato, sin esperar al siguiente dato del LiDAR.
        """
        super().swarm_command_callback(msg)
        if not self.start_flag:
            self.publisher_cmd_vel.publish(Twist())

    ENTRADA_MAX_S = 1.0

    def entradas_perdidas_ahora(self):
        """[Proyecto Final RAV] Nombres de las entradas sin datos recientes (lista vacia = todo al dia)."""
        ahora = time.monotonic()
        return [nombre for nombre, t in (('drive_command', self.ultimo_drive), ('range_data', self.ultimo_rango))
                if t is None or ahora - t > self.ENTRADA_MAX_S]

    def vigilar_entradas(self):
        """[Proyecto Final RAV] Cero de seguridad si faltan entradas recientes con START activo.
        Los dos callbacks tambien consultan entradas_perdidas_ahora() antes de publicar movimiento,
        asi ningun camino puede sobrescribir el cero mientras falte una entrada."""
        if not self.start_flag:
            return
        perdidas = self.entradas_perdidas_ahora()
        if perdidas:
            self.publisher_cmd_vel.publish(Twist())
            if not self.entradas_perdidas:          # avisar solo al empezar la perdida
                self.get_logger().warn('sin %s reciente: velocidad cero de seguridad' % ' ni '.join(perdidas))
        self.entradas_perdidas = bool(perdidas)

    def destroy_node(self):
        """Send a stop twist message and calls the super destroy method."""
        self.publisher_cmd_vel.publish(Twist())
        super().destroy_node()

    def vector_calc(self):
        """
        Calculate an avoidance vector and if it is needed to avoid.

        Returns
        -------
        [avoid_needed{boolean}, direction{Twist}]

        """
        if self.current_ranges is None:
            return [False, None]

        avoid_distance = self.param_max_range
        direction, obstacle_free = ScanCalculationFunctions.potential_field(self.param_front_attraction,
                                                     avoid_distance,
                                                     self.param_max_rotational_velocity,
                                                     self.param_max_translational_velocity,
                                                     self.param_min_range,
                                                     self.param_threshold,
                                                     self.current_ranges,
                                                     self.angles)
        avoid_needed = not obstacle_free

        return [avoid_needed, direction]

    def command_callback(self, msg):
        """
        Publish the received message or adjusts it.

        If it is needed to avoid an obstacle the avoid Twist message is published,
        the given command otherwise
        """
        self.ultimo_drive = time.monotonic()            # [Proyecto Final RAV] para vigilar_entradas
        if self.entradas_perdidas_ahora():              # [Proyecto Final RAV] sin LiDAR reciente: no se
            self.publisher_cmd_vel.publish(Twist())     # reenvia movimiento (prevalece el cero de seguridad)
            return
        self.get_logger().debug('heard: "%s"' % msg)

        [adjust, direction] = self.vector_calc()

        if adjust:
            msg = direction
            self.get_logger().debug('Adjusting to"%s"' % direction)

        self.publisher_cmd_vel.publish(msg)
        self.publisher_proteccion.publish(Bool(data=bool(adjust)))

    def range_data_callback(self, msg):
        """
        Check for every received scan if it is needed to avoid an obstacle.

        If needed publish avoid message, do nothing otherwise.
        """
        self.ultimo_rango = time.monotonic()            # [Proyecto Final RAV] para vigilar_entradas
        self.current_ranges = msg.ranges
        self.angles = msg.angles
        
        self.get_logger().debug('heard: "%s"' % msg)

        [adjust, direction] = self.vector_calc()
        
        if adjust and not self.entradas_perdidas_ahora():   # [Proyecto Final RAV] sin patron: no evade
            self.publisher_cmd_vel.publish(direction)
            self.publisher_proteccion.publish(Bool(data=True))
            self.get_logger().debug('Adjusting to"%s"' % direction)

def main(args=None):
    setup_node.init_and_spin(args, HardwareProtectionLayer)


if __name__ == '__main__':
    main()
