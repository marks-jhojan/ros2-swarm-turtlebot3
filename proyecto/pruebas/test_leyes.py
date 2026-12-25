"""Pruebas de leyes.py (ecuaciones de los algoritmos adicionales). No necesitan ROS.

Ejecutar desde proyecto/:  python3 -m pytest pruebas -q
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..', 'src', 'ros2swarm',
                                'ros2swarm', 'movement_pattern', 'coordination'))
import leyes  # noqa: E402

# Formacion del proyecto: lider 2, V detras; grafo 1-3, 1-0, 3-4; anclados 1 y 3
D = {0: (-1.4, -1.4), 1: (-0.7, -0.7), 2: (0.0, 0.0), 3: (-0.7, 0.7), 4: (-1.4, 1.4)}
VECINOS = {0: [1], 1: [3, 0], 3: [1, 4], 4: [3]}
ANCLADOS = [1, 3]


def test_formacion_perfecta_error_cero():
    poses = {j: leyes.sumar((5.0, 2.0), D[j]) for j in D}      # V exacta con el lider en (5, 2)
    for i in (0, 1, 3, 4):
        q, e = leyes.error_formacion(i, poses, D, VECINOS, ANCLADOS, 2)
        assert leyes.norma(q) < 1e-12 and leyes.norma(e) < 1e-12


def test_error_signo_y_consenso():
    # robot_1 adelantado 0.5 m en x respecto a su puesto: q_1 = (0.5, 0)
    poses = {j: D[j] for j in D}
    poses[1] = (D[1][0] + 0.5, D[1][1])
    q1, e1 = leyes.error_formacion(1, poses, D, VECINOS, ANCLADOS, 2)
    assert q1 == (0.5, 0.0)
    # e_1 = (q1 - q3) + (q1 - q0) + q1 = 3 * q1  (vecinos en su puesto)
    assert abs(e1[0] - 1.5) < 1e-12 and abs(e1[1]) < 1e-12
    # el control P empuja hacia atras (u_x < 0): corrige el adelanto
    u = leyes.ControlPI(0.5, 0.0, 2.0).calcular(e1, 0.1, False)
    assert u[0] < 0


def test_pose_faltante_devuelve_none():
    poses = {j: D[j] for j in D}
    poses[3] = None
    assert leyes.error_formacion(1, poses, D, VECINOS, ANCLADOS, 2) is None


def test_prediccion_p_en_regimen():
    """Modelo integrador con P y lider a v constante: e_ss = -v/kp y q_ss = -(v/kp) H^-1 1."""
    kp, v, dt = 0.5, 0.12, 0.01
    p = {j: D[j] for j in D}
    pi = {j: leyes.ControlPI(kp, 0.0, 2.0) for j in (0, 1, 3, 4)}
    for _ in range(int(60 / dt)):                              # 60 s simulados
        p[2] = (p[2][0] + v * dt, 0.0)
        u = {}
        for i in (0, 1, 3, 4):
            _, e = leyes.error_formacion(i, p, D, VECINOS, ANCLADOS, 2)
            u[i] = pi[i].calcular(e, dt, False)
        for i in u:
            p[i] = leyes.sumar(p[i], leyes.escalar(dt, u[i]))
    retrasos = {i: leyes.error_formacion(i, p, D, VECINOS, ANCLADOS, 2)[0][0] for i in (0, 1, 3, 4)}
    # H^-1 1 = (3, 2, 2, 3) en el orden (0, 1, 3, 4)  ->  retrasos -0.72, -0.48, -0.48, -0.72
    assert abs(retrasos[0] + 0.72) < 0.01 and abs(retrasos[1] + 0.48) < 0.01
    assert abs(retrasos[3] + 0.48) < 0.01 and abs(retrasos[4] + 0.72) < 0.01
    E = sum(abs(r) for r in retrasos.values()) / 4
    assert abs(E - 0.60) < 0.01                               # prediccion del diseno


def test_pi_anula_error_en_regimen():
    kp, ki, v, dt = 0.5, 0.1, 0.12, 0.01
    p = {j: D[j] for j in D}
    pi = {j: leyes.ControlPI(kp, ki, 2.0) for j in (0, 1, 3, 4)}
    for _ in range(int(150 / dt)):                             # el PI necesita mas tiempo
        p[2] = (p[2][0] + v * dt, 0.0)
        u = {}
        for i in (0, 1, 3, 4):
            _, e = leyes.error_formacion(i, p, D, VECINOS, ANCLADOS, 2)
            u[i] = pi[i].calcular(e, dt, False)
        for i in u:
            p[i] = leyes.sumar(p[i], leyes.escalar(dt, u[i]))
    E = sum(leyes.norma(leyes.error_formacion(i, p, D, VECINOS, ANCLADOS, 2)[0]) for i in (0, 1, 3, 4)) / 4
    assert E < 0.02
    assert abs(pi[1].z[0] + v / ki) < 0.05                     # z_ss = -v/ki = -1.2


def test_anti_windup():
    pi = leyes.ControlPI(0.5, 0.1, 2.0)
    pi.calcular((1.0, 0.0), 0.5, limitado=True)               # limitado y cargando: no integra
    assert pi.z == [0.0, 0.0]
    pi.z = [1.0, 0.0]
    pi.calcular((-1.0, 0.0), 0.5, limitado=True)              # limitado pero descargando: si integra
    assert pi.z[0] == 0.5
    for _ in range(100):
        pi.calcular((10.0, 0.0), 0.5, limitado=False)
    assert pi.z[0] == 2.0                                     # tope z_max


def test_uniciclo():
    # alineado: avanza con |u| saturado, sin girar
    v, w, lim = leyes.a_uniciclo((1.0, 0.0), 0.0, 1.5, 0.2, 1.5)
    assert v == 0.2 and w == 0.0 and lim
    # objetivo detras: no avanza (v >= 0), gira con el maximo
    v, w, lim = leyes.a_uniciclo((-0.1, 0.0), 0.0, 1.5, 0.2, 1.5)
    assert v == 0.0 and abs(w) == 1.5 and lim
    # u casi nulo: quieto
    assert leyes.a_uniciclo((0.001, 0.0), 0.0, 1.5, 0.2, 1.5) == (0.0, 0.0, False)
    # entrada no finita: quieto
    assert leyes.a_uniciclo((float('nan'), 0.0), 0.0, 1.5, 0.2, 1.5)[:2] == (0.0, 0.0)


def test_envolver_y_lider():
    assert abs(leyes.envolver(3 * math.pi / 2) + math.pi / 2) < 1e-12
    assert leyes.fase_lider(5, 15, 45) == 'FORMAR'
    assert leyes.fase_lider(30, 15, 45) == 'AVANZAR'
    assert leyes.fase_lider(70, 15, 45) == 'DETENER'
    assert leyes.ley_lider('AVANZAR', 0.0, 0.12, 1.5, 1.5) == (0.12, 0.0)
    assert leyes.ley_lider('FORMAR', 0.0, 0.12, 1.5, 1.5)[0] == 0.0


def test_seguidor_no_anclado_no_necesita_al_lider():
    # robot_0 solo ve a robot_1 (no esta anclado): sin la pose del lider igual calcula e_0
    poses = {j: D[j] for j in D}
    poses[2] = None
    q0, e0 = leyes.error_formacion(0, poses, D, VECINOS, ANCLADOS, 2)
    assert q0 is None and leyes.norma(e0) < 1e-12
    # robot_1 SI esta anclado: sin lider no puede calcular
    assert leyes.error_formacion(1, poses, D, VECINOS, ANCLADOS, 2) is None


def test_valores_no_finitos():
    nan = float('nan')
    assert leyes.a_uniciclo((0.1, 0.0), nan, 1.5, 0.2, 1.5) == (0.0, 0.0, False)   # rumbo NaN
    poses = {j: D[j] for j in D}
    poses[3] = (nan, 0.0)
    assert leyes.error_formacion(1, poses, D, VECINOS, ANCLADOS, 2) is None        # vecino NaN
    pi = leyes.ControlPI(0.5, 0.1, 2.0)
    pi.integrar((nan, 0.0), 0.1, False)
    assert pi.z == [0.0, 0.0]                                                     # no contamina z


def test_integrar_dt_invalido_y_descarga_sin_cruzar_cero():
    pi = leyes.ControlPI(0.5, 0.1, 2.0)
    for dt in (0.0, -0.1, 0.6):
        pi.integrar((1.0, 1.0), dt, False)
    assert pi.z == [0.0, 0.0]
    pi.z = [0.01, 0.0]
    pi.integrar((-1.0, 0.0), 0.1, limitado=True)   # descarga de 0.01 con paso -0.1: se detiene en 0
    assert pi.z[0] == 0.0
