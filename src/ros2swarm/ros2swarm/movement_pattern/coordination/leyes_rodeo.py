"""
leyes_rodeo.py — Ecuaciones del ALGORITMO ADICIONAL 2: contencion y rodeo de un objetivo fijo.
SIN ROS: se prueban sin Gazebo (pruebas/test_leyes.py).

Contenido
  polar             posicion -> (r, phi) respecto al objetivo
  angulos_equipo    angulo de cada robot (con el caso r ~ 0 resuelto)
  espacios_anillo   orden en el anillo y hueco delante / detras de cada robot
  ley_rodeo         control: radial P + giro comun + consenso de huecos  ->  vector u

Idea: los N robots rodean el objetivo c en un circulo de radio R, repartidos a 2*pi/N y
girando juntos a omega0. Ningun robot tiene puesto asignado: el orden en el anillo EMERGE
de donde esta cada uno.
"""
import math

try:
    from ros2swarm.movement_pattern.coordination.leyes import finito
except ImportError:                  # pruebas sin ROS (pruebas/test_leyes.py): modulo suelto
    from leyes import finito

DOS_PI = 2.0 * math.pi
R_MINIMO = 0.05          # [m] mas cerca del objetivo el angulo no esta definido


def polar(p, c):
    """(r, phi) de la posicion p respecto al objetivo c, con phi en [0, 2*pi).

    Ojo: aqui se usa 'mod 2*pi' (posicion en el anillo), NO envolver() a [-pi, pi]
    (que es para errores de rumbo).
    """
    dx, dy = p[0] - c[0], p[1] - c[1]
    return math.hypot(dx, dy), math.atan2(dy, dx) % DOS_PI


def angulos_equipo(poses, c, anteriores, n):
    """Angulo phi_j de cada robot j. Si r_j < R_MINIMO (encima del objetivo) se usa el angulo
    del ciclo anterior o, si no existe, 2*pi*j/N (determinista: todos los robots calculan igual).

    poses: {j: (x, y)}   anteriores: {j: phi_j del ciclo anterior}
    Devuelve ({j: r_j}, {j: phi_j}).
    """
    radios, angulos = {}, {}
    for j, p in poses.items():
        r, phi = polar(p, c)
        if r < R_MINIMO:
            phi = anteriores.get(j, DOS_PI * j / n)
        radios[j], angulos[j] = r, phi
    return radios, angulos


def espacios_anillo(angulos):
    """Huecos angulares del anillo.

    Se ordenan los robots por phi (empate -> menor indice). Huecos consecutivos SIN modulo y
    cierre explicito, asi la suma es siempre 2*pi (un empate da hueco 0, que es valido):
        g_(k) = phi_(k+1) - phi_(k)   (k < N)        g_(N) = phi_(1) + 2*pi - phi_(N)

    Devuelve {j: (hueco_delante, hueco_detras, siguiente, anterior)}:
      hueco_delante = g_j     (de j hasta el siguiente en sentido antihorario)
      hueco_detras  = g_(j-)  (del anterior hasta j)
    """
    orden = sorted(angulos, key=lambda j: (angulos[j], j))
    n = len(orden)
    delante = {}
    for k, j in enumerate(orden):
        siguiente = orden[(k + 1) % n]
        g = angulos[siguiente] - angulos[j] if k < n - 1 else angulos[siguiente] + DOS_PI - angulos[j]
        delante[j] = (g, siguiente)
    res = {}
    for k, j in enumerate(orden):
        anterior = orden[k - 1]                   # k = 0 -> el ultimo (cierre del anillo)
        res[j] = (delante[j][0], delante[anterior][0], delante[j][1], anterior)
    return res


def ley_rodeo(r, phi, hueco_delante, hueco_detras, R, k_r, k_phi, omega0):
    """Ley de control del rodeo para un robot.

        v_r = -k_r (r - R)                                    control P del radio
        v_t = omega0 R + (k_phi / 2) (hueco_delante - hueco_detras)
                                                              giro comun + consenso de huecos
        u   = v_r e_r + v_t e_phi,   e_r = (cos phi, sin phi),  e_phi = (-sin phi, cos phi)

    Si hay mas hueco delante que detras, el robot acelera en sentido antihorario (y viceversa):
    los huecos tienden a igualarse en 2*pi/N. Devuelve (u, v_r, v_t), o None si algo no es finito.
    """
    if not finito(r, phi, hueco_delante, hueco_detras):
        return None
    v_r = -k_r * (r - R)
    v_t = omega0 * R + 0.5 * k_phi * (hueco_delante - hueco_detras)
    c, s = math.cos(phi), math.sin(phi)
    u = (v_r * c - v_t * s, v_r * s + v_t * c)
    return u, v_r, v_t
