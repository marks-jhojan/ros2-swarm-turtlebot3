"""Pruebas del Algoritmo 2 (leyes_rodeo.py) y de sus metricas. No necesitan ROS.

Ejecutar desde proyecto/:  python3 -m pytest pruebas -q
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..', 'src', 'ros2swarm',
                                'ros2swarm', 'movement_pattern', 'coordination'))
import leyes_rodeo as lr  # noqa: E402
import metricas  # noqa: E402

C, R, N = (3.0, 0.0), 1.2, 5
DOS_PI = 2 * math.pi


def anillo(angulos, radio=R):
    return {j: (C[0] + radio * math.cos(a), C[1] + radio * math.sin(a)) for j, a in enumerate(angulos)}


def test_polar_angulo_en_0_2pi():
    r, phi = lr.polar((3.0, -1.0), C)
    assert abs(r - 1.0) < 1e-12 and abs(phi - 1.5 * math.pi) < 1e-12


def test_huecos_suman_2pi_y_cierran_el_anillo():
    ang = {0: 0.1, 1: 2.0, 2: 6.0, 3: 3.5, 4: 1.0}
    h = lr.espacios_anillo(ang)
    assert abs(sum(v[0] for v in h.values()) - DOS_PI) < 1e-12
    assert h[2][2] == 0 and h[0][3] == 2                      # despues de 6.0 viene 0.1 (cierre)
    assert abs(h[2][0] - (0.1 + DOS_PI - 6.0)) < 1e-12        # hueco de cierre
    for j, (delante, detras, sig, ant) in h.items():          # el hueco de detras es el de delante del anterior
        assert abs(detras - h[ant][0]) < 1e-12 and h[sig][3] == j


def test_empate_da_hueco_cero_y_orden_por_indice():
    h = lr.espacios_anillo({0: 1.0, 1: 1.0, 2: 3.0})
    assert h[0][0] == 0.0 and h[0][2] == 1


def test_equilibrio_solo_giro_comun():
    ang = [DOS_PI * k / N for k in range(N)]
    radios, angulos = lr.angulos_equipo(anillo(ang), C, {}, N)
    h = lr.espacios_anillo(angulos)
    for j in range(N):
        u, v_r, v_t = lr.ley_rodeo(radios[j], angulos[j], h[j][0], h[j][1], R, 0.6, 0.4, 0.05)
        assert abs(v_r) < 1e-9 and abs(v_t - 0.05 * R) < 1e-9
        e_phi = (-math.sin(angulos[j]), math.cos(angulos[j]))   # u es tangente (antihorario)
        assert abs(u[0] - v_t * e_phi[0]) < 1e-9 and abs(u[1] - v_t * e_phi[1]) < 1e-9


def test_radial_lejos_va_hacia_el_objetivo():
    u, v_r, _ = lr.ley_rodeo(3.0, math.pi, 1.0, 1.0, R, 0.6, 0.4, 0.0)
    assert v_r < 0 and u[0] > 0                                # esta a la izquierda: avanza en +x


def test_mas_hueco_delante_acelera_antihorario():
    _, _, v_t = lr.ley_rodeo(R, 0.0, 2.0, 0.5, R, 0.6, 0.4, 0.05)
    assert v_t > 0.05 * R
    _, _, v_t = lr.ley_rodeo(R, 0.0, 0.5, 2.0, R, 0.6, 0.4, 0.05)
    assert v_t < 0.05 * R


def test_sin_consenso_no_reparte():
    _, _, v_t = lr.ley_rodeo(R, 0.0, 4.0, 0.3, R, 0.6, 0.0, 0.05)
    assert abs(v_t - 0.05 * R) < 1e-12


def test_robot_sobre_el_objetivo_usa_angulo_previo_o_determinista():
    _, a = lr.angulos_equipo({0: C, 1: (4.0, 0.0)}, C, {0: 2.5}, N)
    assert a[0] == 2.5
    _, a = lr.angulos_equipo({3: C}, C, {}, N)
    assert abs(a[3] - DOS_PI * 3 / N) < 1e-12


def test_no_finito_devuelve_none():
    assert lr.ley_rodeo(float('nan'), 0.0, 1.0, 1.0, R, 0.6, 0.4, 0.05) is None


def test_consenso_iguala_huecos_modelo_integrador():
    """Integrando phi' = v_t / R desde la linea de aparicion los huecos tienden a 2*pi/N."""
    phis = [math.atan2(y, -3.0) % DOS_PI for y in (-3.0, -1.5, 0.0, 1.5, 3.0)]
    for _ in range(600):                                       # 60 s con T = 0.1 s
        h = lr.espacios_anillo(dict(enumerate(phis)))
        phis = [(phis[j] + 0.1 * lr.ley_rodeo(R, phis[j], h[j][0], h[j][1], R, 0.6, 0.4, 0.05)[2] / R) % DOS_PI
                for j in range(N)]
    assert metricas.desuniformidad(phis) < 1e-3


def test_desuniformidad_y_huecos_de_metricas():
    assert metricas.desuniformidad([DOS_PI * k / 5 for k in range(5)]) < 1e-12
    assert abs(sum(metricas.huecos_angulares([0.1, 6.0, 3.0])) - DOS_PI) < 1e-12
    assert metricas.desuniformidad([1.0, 1.0]) > 3.0           # dos robots juntos: huecos 0 y 2*pi


def test_velocidad_angular_cruza_cero():
    serie = [(0.1 * k, [(0.05 * 0.1 * k + DOS_PI - 0.2) % DOS_PI]) for k in range(101)]   # pasa por 2*pi -> 0
    assert abs(metricas.velocidad_angular_anillo(serie) - 0.05) < 1e-9


def test_metricas_rodeo_convergencia():
    ideal = [DOS_PI * k / 5 for k in range(5)]
    serie = [(0.1 * k, [3.0] * 5, [0.1] * 5) for k in range(100)]                       # lejos y juntos
    serie += [(10.0 + 0.1 * k, [R] * 5, [(a + 0.005 * k) % DOS_PI for a in ideal]) for k in range(200)]
    m = metricas.metricas_rodeo(serie, R)
    assert abs(m['tiempo_convergencia_s'] - 10.0) < 1e-9
    assert m['error_radial_final_m'] < 1e-9 and m['desuniformidad_final_rad'] < 1e-9
    assert abs(m['velocidad_angular_rad_s'] - 0.05) < 1e-6
    assert metricas.metricas_rodeo(serie[:100], R)['tiempo_convergencia_s'] is None
