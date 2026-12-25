#!/usr/bin/env python3
#    Copyright 2021 Marian Begemann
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

import rclpy


def init_and_spin(args, pattern_node):
    """Init rclpy, spin the given pattern node and handles the destruction.

    :param args: rclpy arguments
    :param pattern_node: the pattern node constructor as function
    """
    # MODIFICADO respecto a ROS2swarm: semilla aleatoria opcional por robot (variable ACT8_SEED)
    import os, sys, re, random
    import numpy as np
    if 'ACT8_SEED' in os.environ:
        match = re.search(r'__ns:=/robot_(\d+)', ' '.join(sys.argv))
        rid = int(match.group(1)) if match else 0
        seed = int(os.environ['ACT8_SEED']) + 1009 * rid
        random.seed(seed)
        np.random.seed(seed)
    rclpy.init(args=args)
    rclpy.spin(pattern_node())
    pattern_node.destroy_node()
    rclpy.shutdown()
