# Enjambre ROS 2 con TurtleBot3: patrones, formación y rodeo

*[English version](README.md)*

Simulación de cinco robots TurtleBot3 Burger en Gazebo. Ejecuta diez patrones de comportamiento de
[ROS2swarm](https://github.com/ROS2swarm/ROS2swarm) y añade dos algoritmos de coordinación
multirrobot, cada uno con su controlador, y un lanzador que registra y evalúa cada corrida.

![Rodeo: error radial y desuniformidad angular, con y sin consenso](docs/results/comparativa_rodeo.png)

## Qué viene de ROS2swarm y qué se añadió

| De ROS2swarm (Apache-2.0) | Añadido en este proyecto |
|---|---|
| Los diez patrones, la capa de sensores, los mensajes, los launch de Gazebo y casi todos los mundos | `src/ros2swarm/ros2swarm/movement_pattern/coordination/`: formación, rodeo e intercambio de poses |
| Capa de protección (modificada aquí) | YAML y launch de ambos algoritmos |
| | `proyecto/`: lanzador, supervisor de la misión, métricas, gráficas y pruebas |

Se modificaron seis archivos de ROS2swarm. [CHANGES.md](CHANGES.md) enumera todos los archivos
añadidos y modificados, según la comparación con el commit `1049932` de ROS2swarm.

## Los dos algoritmos

**1. Formación con líder, control P o PI.** `robot_2` es el líder y los otros cuatro forman una V
detrás. Cada seguidor usa las poses de sus vecinos en un grafo fijo (y la del líder, si está anclado):

`e_i = Σ_j (q_i − q_j) + b_i q_i`, `u_i = −k_p e_i − k_i z_i`, donde `z_i` es la integral de `e_i`,
con anti-windup por integración condicionada.

**2. Rodeo de un objetivo fijo.** Los robots se reparten en un círculo de radio `R` y giran juntos,
sin puestos asignados:

`v_r = −k_r (r − R)`, `v_t = ω₀ R + (k_φ / 2)(hueco_delante − hueco_detrás)`

Las ecuaciones están en `leyes.py` y `leyes_rodeo.py`, sin depender de ROS.

## Requisitos

- Ubuntu 20.04, ROS 2 Foxy, Gazebo 11, Python 3.8
- Paquetes de TurtleBot3 para Foxy, NumPy, Matplotlib y PyYAML; pytest para las pruebas

```bash
sudo apt update
sudo apt install -y ros-foxy-desktop ros-foxy-gazebo-ros-pkgs ros-foxy-turtlebot3 \
     ros-foxy-turtlebot3-gazebo ros-foxy-turtlebot3-msgs ros-foxy-xacro \
     python3-colcon-common-extensions python3-numpy python3-matplotlib python3-yaml \
     python3-pytest git
```

## Compilación

Desde la raíz de este repositorio:

```bash
source /opt/ros/foxy/setup.bash
colcon build --symlink-install --packages-select communication_interfaces ros2swarm launch_gazebo
```

## Ejecución

```bash
./lanzar.sh                      # menú
./lanzar.sh 7                    # un patrón (Random Walk)
./lanzar.sh 12 formacion_kp=0.8  # cambia un parámetro solo en esa corrida
./lanzar.sh todos                # los diez patrones seguidos
```

| Opción | Ejecuta |
|---|---|
| 1–7 | Aggregation, Attraction, Attraction 2, Dispersion, Drive, Minimalist Flocking, Random Walk |
| 8–10 | Discussed Dispersion, Voter Model, Majority Rule |
| 11, 12, 13 | Formación con P, con PI y comparación de ambas |
| 14, 15, 16 | Rodeo con consenso, sin consenso y comparación de ambos |

Cada corrida se guarda en `resultados/` (CSV, gráficas, parámetros efectivos y `resumen.json`).
Pruebas que no necesitan ROS ni Gazebo:

```bash
cd proyecto
python3 -m pytest pruebas -q
bash pruebas/test_launcher.sh    # solo Linux (usa flock y pgrep)
```

## Resultados

Simulación en Gazebo, tres corridas por variante y las mismas posiciones iniciales.

| Formación | P (`k_p`=0,5) | PI (`k_p`=0,5, `k_i`=0,1) |
|---|---|---|
| Error de seguimiento mientras avanza el líder | 0,599 m | 0,016 m |
| Sobrepaso al detenerse el líder | −0,065 m (no hay) | 0,405 m |
| Recuperación tras la parada (error < 0,15 m) | 7,1 s | 13,8 s |

El PI elimina casi todo el error de seguimiento, a cambio de sobrepaso y una recuperación más lenta.

| Rodeo | Con consenso | Sin consenso |
|---|---|---|
| Corridas con reparto uniforme | 3 de 3 (27,0 s) | 0 de 3 |
| Error radial medio, últimos 10 s | 3 mm | 3 mm |
| Distancia mínima entre centros de robots | 0,58 m | 0,19 m |

Las tablas completas, los barridos de ganancias y series CSV de muestra están en
[docs/results](docs/results).

![Formación: P frente a PI](docs/results/comparativa_P_vs_PI.png)

## Limitaciones

- Solo simulación; no se probó en robots físicos.
- Las poses salen de Gazebo, como si hubiera localización externa. El LiDAR lo usan la capa de
  protección y los patrones de ROS2swarm, no sirve para localizar a los compañeros.
- El rodeo necesita las poses de todo el equipo y su objetivo es fijo.
- Tres corridas por variante (una por punto en los barridos) es una muestra pequeña.
- Gazebo 11 falla a veces al crear los robots; el lanzador reintenta una vez.
- Este repositorio es una copia limpia del workspace original. No se ha vuelto a compilar ni a
  simular después de la limpieza.

## Créditos y licencia

Basado en [ROS2swarm](https://github.com/ROS2swarm/ROS2swarm), de Tanja Katharina Kaiser, Marian
Johannes Begemann y [sus colaboradores](https://github.com/ROS2swarm/ROS2swarm/blob/master/CONTRIBUTORS.md).
Algunos archivos llevan además avisos de ROBOTIS y Open Source Robotics Foundation; se conservan todos.
Este no es un proyecto oficial de ROS2swarm.

Se distribuye bajo la [licencia Apache 2.0](LICENSE).
