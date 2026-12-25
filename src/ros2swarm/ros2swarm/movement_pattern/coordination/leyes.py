"""
leyes.py — Ecuaciones de los algoritmos adicionales (SIN ROS: se prueban sin Gazebo).

Contenido
  Vectores 2D ........ sumar, restar, escalar, norma, envolver
  Utilidades ......... finito            (descarta NaN / inf)
  Algoritmo 1 ........ error_formacion   (consenso de desplazamientos con lider)
                       ControlPI         (P si ki = 0, PI si ki > 0, con anti-windup)
                       ley_lider         (maquina de estados FORMAR -> AVANZAR -> DETENER)
  Capa comun ......... a_uniciclo        (vector deseado u -> velocidades v, w del TurtleBot)

Convenciones: posiciones en metros, angulos en radianes, velocidades en m/s y rad/s.
Un vector 2D es una tupla (x, y).
"""
import math

# --------------------------------------------------------------------------
# Vectores 2D (se escriben a mano para que cada operacion sea visible)
# --------------------------------------------------------------------------


def sumar(a, b):
    return (a[0] + b[0], a[1] + b[1])


def restar(a, b):
    return (a[0] - b[0], a[1] - b[1])


def escalar(k, a):
    return (k * a[0], k * a[1])


def norma(a):
    return math.hypot(a[0], a[1])


def envolver(angulo):
    """Lleva un angulo a [-pi, pi] (el giro mas corto)."""
    return math.atan2(math.sin(angulo), math.cos(angulo))


# --------------------------------------------------------------------------
# Algoritmo 1: formacion con lider (consenso de desplazamientos)
# --------------------------------------------------------------------------

def finito(*valores):
    """True si todos los numeros (o componentes de vectores) son finitos (sin NaN ni inf)."""
    for v in valores:
        for x in (v if isinstance(v, (tuple, list)) else (v,)):
            if x is None or not math.isfinite(x):
                return False
    return True


def error_formacion(i, poses, desplazamientos, vecinos, anclados, lider):
    """Error de consenso e_i del seguidor i (y su error geometrico q_i, para registrar).

        e_i = sum_j [(p_i - p_j) - (d_i - d_j)]  +  b_i (p_i - p_L - d_i)
            = sum_j (q_i - q_j)                  +  b_i q_i          con  q_i = p_i - p_L - d_i

    Solo usa lo que el robot i recibe del grafo: sus vecinos j y, si esta anclado (b_i = 1),
    el lider. q_i (cuanto se aleja de SU puesto en la V) solo se calcula si llega la pose
    del lider; sirve para medir, no para controlar.

    poses:            {robot: (x, y)}  posiciones actuales (None = no disponible)
    desplazamientos:  {robot: (dx, dy)} puesto de cada robot respecto al lider
    vecinos:          {robot: [vecinos]} grafo no dirigido entre seguidores
    anclados:         robots que reciben informacion directa del lider (b_i = 1)
    Devuelve (q_i o None, e_i) o None si falta una pose NECESARIA para e_i.
    """
    anclado = i in anclados
    necesarios = [i] + list(vecinos.get(i, [])) + ([lider] if anclado else [])
    if any(poses.get(j) is None or not finito(poses[j]) for j in necesarios):
        return None
    p_i, d_i = poses[i], desplazamientos[i]
    e_i = (0.0, 0.0)
    for j in vecinos.get(i, []):                 # termino de consenso con los vecinos
        e_i = sumar(e_i, restar(restar(p_i, poses[j]), restar(d_i, desplazamientos[j])))
    q_i = None
    if poses.get(lider) is not None and finito(poses[lider]):
        q_i = restar(restar(p_i, poses[lider]), d_i)
    if anclado:                                  # termino de anclaje al lider
        e_i = sumar(e_i, q_i)
    return q_i, e_i


class ControlPI:
    """u = -kp * e - ki * z,   z = integral de e   (ki = 0 -> control P puro).

    Uso en cada ciclo (orden importante):
      1. u0 = salida(e)                     mando con el integral ACTUAL
      2. ver si u0 deja limitado al robot   (saturacion, giro grande, proteccion)
      3. integrar(e, dt, limitado)          anti-windup por integracion condicionada
      4. u = salida(e)                      mando final
    Anti-windup: si el actuador esta limitado solo se integra la componente que DESCARGA z
    (e_k * z_k < 0), y esa descarga se detiene en 0 (no cruza de signo). Siempre |z_k| <= z_max.
    """

    def __init__(self, kp, ki, z_max):
        self.kp, self.ki, self.z_max = kp, ki, z_max
        self.z = [0.0, 0.0]

    def reiniciar(self):
        self.z = [0.0, 0.0]

    def salida(self, e):
        return (-self.kp * e[0] - self.ki * self.z[0],
                -self.kp * e[1] - self.ki * self.z[1])

    def integrar(self, e, dt, limitado):
        if self.ki <= 0.0 or not 0.0 < dt <= 0.5 or not finito(e):
            return                                   # P puro, dt invalido o error no finito
        for k in (0, 1):
            nuevo = self.z[k] + e[k] * dt
            if limitado:
                if e[k] * self.z[k] >= 0.0:          # cargaria el integral: no se integra
                    continue
                if nuevo * self.z[k] < 0.0:          # la descarga no pasa de cero
                    nuevo = 0.0
            self.z[k] = max(-self.z_max, min(self.z_max, nuevo))

    def calcular(self, e, dt, limitado):
        """Atajo para pruebas y simulaciones simples: integrar y devolver el mando."""
        self.integrar(e, dt, limitado)
        return self.salida(e)


def fase_lider(t, t_formar, t_avanzar):
    """FORMAR (quieto) -> AVANZAR (recta a velocidad constante) -> DETENER (quieto)."""
    if t < t_formar:
        return 'FORMAR'
    if t < t_formar + t_avanzar:
        return 'AVANZAR'
    return 'DETENER'


def ley_lider(fase, theta, v_lider, k_w, w_max):
    """El lider solo avanza en AVANZAR y siempre corrige su rumbo hacia 0 rad (eje +x)."""
    v = v_lider if fase == 'AVANZAR' else 0.0
    w = max(-w_max, min(w_max, k_w * envolver(0.0 - theta)))
    return v, w


# --------------------------------------------------------------------------
# Capa comun: de un vector deseado u a las velocidades del robot (uniciclo)
# --------------------------------------------------------------------------

def a_uniciclo(u, theta, k_w, v_max, w_max, u_min=0.02):
    """Orienta el robot hacia u y avanza segun cuanto este alineado.

        theta_e = envolver(atan2(u_y, u_x) - theta)
        v = sat(|u| cos(theta_e), 0, v_max)          (no retrocede)
        w = sat(k_w * theta_e, -w_max, w_max)

    Devuelve (v, w, limitado). limitado = True si v o w saturan o si |theta_e| > pi/4
    (el coseno esta recortando el avance): lo usa el anti-windup del PI.
    """
    if not finito(u, theta):                     # NaN/inf en el mando o en el rumbo: quieto
        return 0.0, 0.0, False
    magnitud = norma(u)
    if magnitud < u_min:
        return 0.0, 0.0, False
    theta_e = envolver(math.atan2(u[1], u[0]) - theta)
    v_ideal = magnitud * math.cos(theta_e)
    w_ideal = k_w * theta_e
    v = min(max(v_ideal, 0.0), v_max)
    w = max(-w_max, min(w_max, w_ideal))
    limitado = v_ideal > v_max or abs(w_ideal) > w_max or abs(theta_e) > math.pi / 4
    return v, w, limitado
