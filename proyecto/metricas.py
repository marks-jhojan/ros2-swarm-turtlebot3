"""
metricas.py — Funciones puras para medir el comportamiento del enjambre.

"Puras" = solo reciben numeros y devuelven numeros: no usan ROS, asi se pueden
probar sin Gazebo (ver pruebas/test_metricas.py).

Convencion: una pose es una tupla (x, y) en metros, o None si ese robot todavia
no tiene datos. Las funciones ignoran los None; si no hay datos suficientes
devuelven None en lugar de lanzar una excepcion.
"""
import math
from collections import Counter
from typing import Dict, List, Optional, Tuple

Pose = Optional[Tuple[float, float]]


def _presentes(poses: List[Pose]) -> List[Tuple[float, float]]:
    """Filtra los robots que si tienen pose."""
    return [p for p in poses if p is not None]


def distancia_minima(poses: List[Pose]) -> Optional[float]:
    """Menor distancia entre dos robots cualesquiera [m] (proxy de contacto).

    Recorre todos los pares (i, j) con i < j: para 5 robots son 10 pares.
    """
    p = _presentes(poses)
    if len(p) < 2:
        return None
    mejor = math.inf
    for i in range(len(p)):
        for j in range(i + 1, len(p)):
            d = math.hypot(p[i][0] - p[j][0], p[i][1] - p[j][1])
            mejor = min(mejor, d)
    return mejor


def radio_grupo(poses: List[Pose]) -> Optional[float]:
    """Distancia media de los robots a su centroide [m].

    Valor chico = grupo reunido (aggregation); valor grande = grupo disperso (dispersion).
    """
    p = _presentes(poses)
    if not p:
        return None
    cx = sum(x for x, _ in p) / len(p)          # centroide en x
    cy = sum(y for _, y in p) / len(p)          # centroide en y
    return sum(math.hypot(x - cx, y - cy) for x, y in p) / len(p)


def fraccion_mayoria(opiniones: Dict[int, int], n_esperado: Optional[int] = None) -> Optional[float]:
    """Fraccion de robots que comparten la opinion mas frecuente (0..1).

    1.0 significa consenso: todos opinan lo mismo (patrones de votacion).
    Si se indica n_esperado y aun no opinaron todos, devuelve None: un consenso de
    "3 de 3" no es consenso del equipo de 5.
    """
    if not opiniones or (n_esperado is not None and len(opiniones) < n_esperado):
        return None
    conteo = Counter(opiniones.values())          # {opinion: cuantos robots}
    return conteo.most_common(1)[0][1] / len(opiniones)


def yaw_de_cuaternion(x: float, y: float, z: float, w: float) -> float:
    """Rumbo (giro alrededor de z) [rad] a partir del cuaternion de Gazebo."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


# ---------------------------------------------------------------------------
# Metricas de los algoritmos adicionales
# ---------------------------------------------------------------------------

def norma2(v) -> float:
    """Norma de un vector 2D dado como lista o tupla."""
    return math.hypot(v[0], v[1])


def tiempo_sostenido(serie: List[Tuple[float, float]], umbral: float, sostenido: float,
                     hueco_max: float = 0.5) -> Optional[float]:
    """Primer instante t desde el cual el valor queda < umbral durante al menos 'sostenido' s.

    serie = [(t, valor), ...] ordenada por t. Devuelve None si nunca ocurre ("no converge").
    Si entre dos muestras pasan mas de 'hueco_max' s, no se sabe que paso: la cuenta se reinicia.
    """
    inicio, t_prev = None, None
    for t, valor in serie:
        if t_prev is not None and t - t_prev > hueco_max:
            inicio = None
        t_prev = t
        if valor < umbral:
            if inicio is None:
                inicio = t
            if t - inicio >= sostenido:
                return inicio
        else:
            inicio = None
    return None


def metricas_formacion(serie, n_limitado=0, n_proteccion=0, n_ciclos=0):
    """Metricas del Algoritmo 1. serie = [(t, fase, E, [q_x de cada seguidor]), ...].

    tiempo_formacion_s    : en FORMAR, primer t con E < 0.15 m sostenido 3 s (None = no lo logro)
    error_fin_formar_m    : E en el ultimo instante de FORMAR (justo antes de que el lider avance)
    error_seguimiento_m   : E medio en los ultimos 15 s de AVANZAR (P vs PI)
    sobrepaso_m           : en DETENER, maximo q_x con signo (+ = el seguidor se paso de su puesto)
    error_final_m         : E medio en los ultimos 5 s
    """
    def fase(nombre):
        return [(t, E, qx) for t, f, E, qx in serie if f == nombre]
    formar, avanzar, detener = fase('FORMAR'), fase('AVANZAR'), fase('DETENER')
    res = {'tiempo_formacion_s': tiempo_sostenido([(t, E) for t, E, _ in formar], 0.15, 3.0),
           'error_fin_formar_m': formar[-1][1] if formar else None,
           'error_seguimiento_m': None, 'sobrepaso_m': None, 'error_final_m': None,
           'E_maximo_m': max((E for _, _, E, _ in serie), default=None),
           # % de ciclos de control de los seguidores en que el actuador estuvo limitado
           # (v o w saturadas, o giro > 45 grados) / la capa de proteccion actuo (ventana 0.3 s)
           'ciclos_limitados_pct': 100.0 * n_limitado / n_ciclos if n_ciclos else None,
           'ciclos_con_proteccion_pct': 100.0 * n_proteccion / n_ciclos if n_ciclos else None}
    if avanzar:
        t_fin = avanzar[-1][0]
        ventana = [E for t, E, _ in avanzar if t >= t_fin - 15.0]
        res['error_seguimiento_m'] = sum(ventana) / len(ventana)
    if detener:
        res['sobrepaso_m'] = max(max(qx) for _, _, qx in detener)
        t_det = detener[0][0]
        t_rec = tiempo_sostenido([(t, E) for t, E, _ in detener], 0.15, 3.0)
        # recuperacion: desde que el lider se detiene hasta E < 0.15 m sostenido 3 s
        res['tiempo_recuperacion_s'] = None if t_rec is None else t_rec - t_det
    if serie:
        t_fin = serie[-1][0]
        ventana = [E for t, _, E, _ in serie if t >= t_fin - 5.0]
        res['error_final_m'] = sum(ventana) / len(ventana)
    return res


# ---------------------------------------------------------------------------
# Algoritmo 2: rodeo (se calcula aqui de forma INDEPENDIENTE a leyes_rodeo.py)
# ---------------------------------------------------------------------------

def huecos_angulares(angulos: List[float]) -> List[float]:
    """Huecos entre robots consecutivos del anillo [rad]; suman 2*pi.

    angulos: phi de cada robot en [0, 2*pi). Se ordenan y se cierra el anillo con +2*pi.
    """
    a = sorted(angulos)
    return [a[k + 1] - a[k] for k in range(len(a) - 1)] + [a[0] + 2.0 * math.pi - a[-1]]


def desuniformidad(angulos: List[float]) -> Optional[float]:
    """Desviacion tipica de (hueco - 2*pi/N) [rad]. 0 = robots perfectamente repartidos."""
    if len(angulos) < 2:
        return None
    ideal = 2.0 * math.pi / len(angulos)
    g = huecos_angulares(angulos)
    return math.sqrt(sum((x - ideal) ** 2 for x in g) / len(g))


def velocidad_angular_anillo(serie_phi: List[Tuple[float, List[float]]]) -> Optional[float]:
    """Velocidad media de giro del anillo [rad/s]: pendiente del angulo DESENVUELTO de cada robot,
    promediada entre robots. serie_phi = [(t, [phi_0, ..., phi_N-1]), ...] (mismo orden de robots)."""
    if len(serie_phi) < 2 or serie_phi[-1][0] <= serie_phi[0][0]:
        return None
    n = len(serie_phi[0][1])
    total = [0.0] * n
    for (_, a), (_, b) in zip(serie_phi, serie_phi[1:]):
        for i in range(n):
            d = b[i] - a[i]
            total[i] += math.atan2(math.sin(d), math.cos(d))      # paso angular mas corto
    duracion = serie_phi[-1][0] - serie_phi[0][0]
    return sum(total) / n / duracion


def metricas_rodeo(serie, radio, n_limitado=0, n_proteccion=0, n_ciclos=0):
    """Metricas del Algoritmo 2. serie = [(t, [r_i], [phi_i]), ...] (robots en orden fijo).

    error_radial(t)          = media |r_i - R|           desuniformidad(t) = std(hueco - 2*pi/N)
    tiempo_radio_s           : primer t con error radial < 0.10 m sostenido 5 s
    tiempo_reparto_s         : primer t con desuniformidad < 0.15 rad sostenida 5 s
    tiempo_convergencia_s    : primer t con AMBAS condiciones sostenidas 5 s (None = no converge)
    error_radial_final_m, desuniformidad_final_rad : medias de los ultimos 10 s
    velocidad_angular_rad_s  : giro medido del anillo en los ultimos 20 s (a comparar con omega0)
    """
    filas = [(t, sum(abs(r - radio) for r in rs) / len(rs), max(abs(r - radio) for r in rs),
              desuniformidad(ph)) for t, rs, ph in serie]
    radial = [(t, e) for t, e, _, _ in filas]
    reparto = [(t, d) for t, _, _, d in filas]
    ambas = [(t, max(e / 0.10, d / 0.15)) for t, e, _, d in filas]      # < 1 si se cumplen las dos
    res = {'tiempo_radio_s': tiempo_sostenido(radial, 0.10, 5.0),
           'tiempo_reparto_s': tiempo_sostenido(reparto, 0.15, 5.0),
           'tiempo_convergencia_s': tiempo_sostenido(ambas, 1.0, 5.0),
           'error_radial_final_m': None, 'error_radial_max_un_robot_final_m': None,
           'desuniformidad_final_rad': None, 'velocidad_angular_rad_s': None,
           'error_radial_maximo_m': max((m for _, _, m, _ in filas), default=None),
           'ciclos_limitados_pct': 100.0 * n_limitado / n_ciclos if n_ciclos else None,
           'ciclos_con_proteccion_pct': 100.0 * n_proteccion / n_ciclos if n_ciclos else None}
    if filas:
        t_fin = filas[-1][0]
        ult = [f for f in filas if f[0] >= t_fin - 10.0]
        res['error_radial_final_m'] = sum(f[1] for f in ult) / len(ult)
        res['error_radial_max_un_robot_final_m'] = max(f[2] for f in ult)
        res['desuniformidad_final_rad'] = sum(f[3] for f in ult) / len(ult)
        res['velocidad_angular_rad_s'] = velocidad_angular_anillo(
            [(t, ph) for t, _, ph in serie if t >= t_fin - 20.0])
    return res
