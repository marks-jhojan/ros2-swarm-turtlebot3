# Changes with respect to ROS2swarm

Baseline: [ROS2swarm](https://github.com/ROS2swarm/ROS2swarm), `master`, commit
`10499321a98fd51436474991dea5e6caa6fa66c3`. Only its `src/` folder and `LICENSE` are included here.
The lists below come from a file-by-file comparison of `src/`. Files not listed are unchanged.

## Modified files

| File (under `src/`) | Change |
|---|---|
| `ros2swarm/ros2swarm/hardware_protection_layer.py` | Publishes zero velocity without START and right after STOP, and when the drive command or LiDAR data is missing for more than 1 s. Publishes `/robot_i/proteccion_activa` while avoiding an obstacle. |
| `ros2swarm/ros2swarm/voting_pattern/voting_pattern.py` | `get_robot_id` also accepts the `/robot_N` namespace. |
| `ros2swarm/ros2swarm/utils/setup_node.py` | Optional per-robot random seed (`ACT8_SEED`). |
| `ros2swarm/setup.py` | Installs subpackages and registers the two coordination nodes with their launch and YAML files. |
| `launch_gazebo/launch/create_enviroment.launch.py` | `tf_exchange` is optional; `ACT8_CONFIG_DIR` selects a per-run copy of the configuration. |
| `launch_gazebo/launch_gazebo/add_bot_node.py` | `ACT8_HIDE_LIDAR=1` hides the drawing of the LiDAR rays; the sensor is unchanged. |

Each of these files carries a modification notice.

## Added files

- `ros2swarm/ros2swarm/movement_pattern/coordination/`: `leyes.py`, `leyes_rodeo.py`,
  `poses_equipo.py`, `formacion_lider_pattern.py`, `rodeo_pattern.py`, `__init__.py`
- `ros2swarm/config/burger/movement_pattern/coordination/`: `formacion_lider_pattern.yaml`,
  `rodeo_pattern.yaml`
- `ros2swarm/launch/pattern/movement_pattern/coordination/`: `formacion_lider_pattern.launch.py`,
  `rodeo_pattern.launch.py`
- `launch_gazebo/worlds/arena_large_act8.world`: derived from ROS2swarm's `arena_large.world`
  (state update rate, one material and one initial pose changed)

Outside `src/`: `proyecto/`, `docs/`, `lanzar.sh`, `README.md`, `README.es.md`, `CHANGES.md`,
`.gitignore` and `.gitattributes`.
