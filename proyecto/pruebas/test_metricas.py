"""Pruebas de las funciones puras de metricas.py (no necesitan ROS ni Gazebo).

Ejecutar desde la carpeta proyecto/:
    python3 -m pytest pruebas -q
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
import metricas  # noqa: E402


def test_distancia_minima():
    # (0,0)-(0,1) es el par mas cercano: 1.0 m
    assert metricas.distancia_minima([(0.0, 0.0), (3.0, 4.0), (0.0, 1.0)]) == 1.0


def test_radio_grupo():
    # centroide en (0,0); ambos a 1 m
    assert metricas.radio_grupo([(1.0, 0.0), (-1.0, 0.0)]) == 1.0


def test_fraccion_mayoria():
    # opiniones 1,1,2 -> la mayoria (1) la tienen 2 de 3
    assert abs(metricas.fraccion_mayoria({0: 1, 1: 1, 2: 2}) - 2.0 / 3.0) < 1e-12


def test_yaw():
    # cuaternion de un giro de 90 grados alrededor de z
    s = math.sin(math.pi / 4)
    assert abs(metricas.yaw_de_cuaternion(0.0, 0.0, s, s) - math.pi / 2) < 1e-9


def test_robot_ausente():
    # un robot sin pose (None) se ignora; si no hay datos suficientes -> None
    assert metricas.distancia_minima([(0.0, 0.0), None, (0.0, 2.0)]) == 2.0
    assert metricas.distancia_minima([None, None]) is None
    assert metricas.radio_grupo([None]) is None
    assert metricas.fraccion_mayoria({}) is None


def test_mayoria_incompleta():
    # solo 3 de los 5 robots opinaron: no se puede hablar de consenso del equipo
    assert metricas.fraccion_mayoria({0: 1, 1: 1, 2: 1}, n_esperado=5) is None
    assert metricas.fraccion_mayoria({i: 1 for i in range(5)}, n_esperado=5) == 1.0


def test_tiempo_sostenido():
    serie = [(0, 1.0), (1, 0.1), (2, 0.5), (3, 0.1), (4, 0.1), (5, 0.1), (6, 0.1)]
    assert metricas.tiempo_sostenido(serie, 0.15, 3.0, hueco_max=1.0) == 3   # el cruce en t=1 no se sostiene
    assert metricas.tiempo_sostenido(serie, 0.05, 1.0, hueco_max=1.0) is None   # nunca baja de 0.05


def test_metricas_formacion():
    serie = ([(k / 10, 'FORMAR', 0.1, [0.0]) for k in range(0, 150)] +            # muestras cada 0.1 s
             [(k / 10, 'AVANZAR', 0.6, [-0.6]) for k in range(150, 600)] +
             [(k / 10, 'DETENER', 0.2 if k < 700 else 0.1, [0.3]) for k in range(600, 800)])
    m = metricas.metricas_formacion(serie, n_limitado=5, n_proteccion=0, n_ciclos=50)
    assert m['tiempo_formacion_s'] == 0
    assert abs(m['error_seguimiento_m'] - 0.6) < 1e-12
    assert m['sobrepaso_m'] == 0.3
    assert abs(m['tiempo_recuperacion_s'] - 10.0) < 1e-9     # baja de 0.15 m a los 10 s de detenerse
    assert m['ciclos_limitados_pct'] == 10.0


def test_tiempo_sostenido_no_cruza_huecos():
    # dos muestras bajo el umbral separadas 4 s NO acreditan 3 s sostenidos
    assert metricas.tiempo_sostenido([(0, 0.1), (4, 0.1)], 0.15, 3.0) is None
    assert metricas.tiempo_sostenido([(0, 0.1), (4, 0.1)], 0.15, 3.0, hueco_max=10) == 0
