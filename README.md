# ROS 2 swarm with TurtleBot3: patterns, formation and encirclement

*[Versión en español](README.es.md)*

Simulation of five TurtleBot3 Burger robots in Gazebo. It runs ten behaviour patterns from
[ROS2swarm](https://github.com/ROS2swarm/ROS2swarm) and adds two multi-robot coordination
algorithms, each with its own controller, plus a launcher that records and evaluates every run.

![Encirclement: radial error and angular non-uniformity, with and without consensus](docs/results/comparativa_rodeo.png)

## What comes from ROS2swarm and what was added

| From ROS2swarm (Apache-2.0) | Added in this project |
|---|---|
| The ten patterns, sensor layer, messages, Gazebo launch files, most worlds | `src/ros2swarm/ros2swarm/movement_pattern/coordination/`: formation, encirclement and pose exchange |
| Hardware protection layer (modified here) | YAML and launch files of both algorithms |
| | `proyecto/`: launcher, mission supervisor, metrics, plots, tests |

Six ROS2swarm files were modified. [CHANGES.md](CHANGES.md) lists every added and modified file,
obtained by comparing with ROS2swarm commit `1049932`.

## The two algorithms

**1. Leader formation, P or PI control.** `robot_2` leads and the other four form a V behind it.
Each follower uses the poses of its neighbours in a fixed graph (and the leader's, if anchored):

`e_i = Σ_j (q_i − q_j) + b_i q_i`, `u_i = −k_p e_i − k_i z_i`, with `z_i` the integral of `e_i` and
conditional-integration anti-windup.

**2. Encirclement of a fixed target.** The robots spread over a circle of radius `R` and rotate
together, with no assigned slots:

`v_r = −k_r (r − R)`, `v_t = ω₀ R + (k_φ / 2)(gap_ahead − gap_behind)`

The equations live in `leyes.py` and `leyes_rodeo.py`, with no ROS dependency.
Code comments and program messages are in Spanish.

## Requirements

- Ubuntu 20.04, ROS 2 Foxy, Gazebo 11, Python 3.8
- TurtleBot3 packages for Foxy, NumPy, Matplotlib, PyYAML; pytest for the tests

```bash
sudo apt update
sudo apt install -y ros-foxy-desktop ros-foxy-gazebo-ros-pkgs ros-foxy-turtlebot3 \
     ros-foxy-turtlebot3-gazebo ros-foxy-turtlebot3-msgs ros-foxy-xacro \
     python3-colcon-common-extensions python3-numpy python3-matplotlib python3-yaml \
     python3-pytest git
```

## Build

From the root of this repository:

```bash
source /opt/ros/foxy/setup.bash
colcon build --symlink-install --packages-select communication_interfaces ros2swarm launch_gazebo
```

## Run

```bash
./lanzar.sh                      # menu
./lanzar.sh 7                    # one pattern (Random Walk)
./lanzar.sh 12 formacion_kp=0.8  # change a parameter for this run only
./lanzar.sh todos                # the ten patterns in sequence
```

| Option | Runs |
|---|---|
| 1–7 | Aggregation, Attraction, Attraction 2, Dispersion, Drive, Minimalist Flocking, Random Walk |
| 8–10 | Discussed Dispersion, Voter Model, Majority Rule |
| 11, 12, 13 | Formation with P, with PI, and both compared |
| 14, 15, 16 | Encirclement with consensus, without it, and both compared |

Each run is saved in `resultados/` (CSV files, plots, effective parameters and `resumen.json`).
Tests that do not need ROS or Gazebo:

```bash
cd proyecto
python3 -m pytest pruebas -q
bash pruebas/test_launcher.sh    # Linux only (uses flock and pgrep)
```

## Results

Gazebo simulation, three runs per variant, same initial positions.

| Formation | P (`k_p`=0.5) | PI (`k_p`=0.5, `k_i`=0.1) |
|---|---|---|
| Tracking error while the leader advances | 0.599 m | 0.016 m |
| Overshoot when the leader stops | −0.065 m (none) | 0.405 m |
| Recovery after the stop (error < 0.15 m) | 7.1 s | 13.8 s |

PI removes almost all the tracking error, at the cost of overshoot and a slower recovery.

| Encirclement | With consensus | Without consensus |
|---|---|---|
| Runs that reached an even spread | 3 of 3 (27.0 s) | 0 of 3 |
| Mean radial error, last 10 s | 3 mm | 3 mm |
| Minimum distance between robot centres | 0.58 m | 0.19 m |

Full tables, gain sweeps and sample CSV series are in [docs/results](docs/results).

![Formation: P versus PI](docs/results/comparativa_P_vs_PI.png)

## Limitations

- Simulation only; not tested on physical robots.
- Poses come from Gazebo ground truth, equivalent to external localisation. LiDAR is used by the
  protection layer and the ROS2swarm patterns, not to locate teammates.
- Encirclement needs the poses of the whole team, and its target is fixed.
- Three runs per variant (one per point in the gain sweeps) is a small sample.
- Gazebo 11 occasionally crashes while spawning the robots; the launcher retries once.
- This repository is a cleaned copy of the original workspace. It has not been rebuilt or
  simulated again since the clean-up.

## Credits and licence

Based on [ROS2swarm](https://github.com/ROS2swarm/ROS2swarm), by Tanja Katharina Kaiser, Marian
Johannes Begemann and [its contributors](https://github.com/ROS2swarm/ROS2swarm/blob/master/CONTRIBUTORS.md).
Some files also carry ROBOTIS and Open Source Robotics Foundation notices, all kept.
This is not an official ROS2swarm project.

Distributed under the [Apache License 2.0](LICENSE).
