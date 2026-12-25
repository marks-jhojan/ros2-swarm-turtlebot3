"""Lanza el nodo de formacion con lider en un robot (mismo estilo que los patrones de ROS2swarm)."""
import launch_ros.actions
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution


def generate_launch_description():
    robot_namespace = LaunchConfiguration('robot_namespace', default='robot_namespace_default')
    config_dir = LaunchConfiguration('config_dir', default='config_dir_default')
    log_level = LaunchConfiguration('log_level', default='info')

    ld = LaunchDescription()
    ld.add_action(launch_ros.actions.Node(
        package='ros2swarm',
        executable='formacion_lider_pattern',
        namespace=robot_namespace,
        output='screen',
        parameters=[PathJoinSubstitution([config_dir, 'movement_pattern', 'coordination',
                                          'formacion_lider_pattern.yaml']),
                    {'use_sim_time': True}],          # el control usa el reloj de la simulacion
        arguments=['--ros-args', '--log-level', log_level]))
    return ld
