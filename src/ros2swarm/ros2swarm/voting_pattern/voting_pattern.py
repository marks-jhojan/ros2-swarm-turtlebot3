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
# Clase base de los patrones de votacion (archivo de ROS2swarm MODIFICADO).
# Cambio: get_robot_id acepta el namespace /robot_N que usa la simulacion; el original solo
# reconocia robot_namespace_N y las votaciones no identificaban a cada robot.
# ----------------------------------------------------------------------------------------------
from ros2swarm.abstract_pattern import AbstractPattern
import re


class VotingPattern(AbstractPattern):
    """The base class for patterns which include voting."""

    def __init__(self, node_name):
        """Initialize the voting node."""
        super().__init__(node_name)

    def destroy_node(self):
        """Call the super destroy method."""
        super().destroy_node()

    # Numero del robot a partir de su namespace
    def get_robot_id(self):
        # get robot id
        # Actividad 8: acepta /robot_N (simulacion) y robot_namespace_N (formato antiguo)
        matching_pattern = r"(robot_(?:namespace_)?)(\d+)"  # r means raw string
        p = re.compile(matching_pattern)
        m = p.search(str(self.get_namespace()))
        return int(m.group(2))
