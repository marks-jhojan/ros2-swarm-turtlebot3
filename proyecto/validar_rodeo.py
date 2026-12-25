#!/usr/bin/env python3
"""
validar_rodeo.py — Revisa los parametros del rodeo ANTES de lanzar Gazebo (lo llama lanzar.sh).

Uso: python3 validar_rodeo.py <rodeo_pattern.yaml> <n_robots>
Sale con 0 si todo es coherente; si no, explica que falla y sale con 1.
Imprime CENTRO=x,y (lo usa lanzar.sh para colocar la marca del objetivo en Gazebo).
"""
import math
import sys

import yaml


def main():
    ruta, n_robots = sys.argv[1], int(sys.argv[2])
    p = yaml.safe_load(open(ruta))['/**']['ros__parameters']
    errores = []

    def num(clave, minimo=None, estricto=False):
        v = p.get(clave)
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
            errores.append('%s debe ser un numero finito (vale %r)' % (clave, v))
            return None
        if minimo is not None and (v <= minimo if estricto else v < minimo):
            errores.append('%s debe ser %s %g (vale %g)' % (clave, '>' if estricto else '>=', minimo, v))
        return v

    if p.get('rodeo_n_robots') != n_robots:
        errores.append('rodeo_n_robots = %r pero se lanzan %d robots' % (p.get('rodeo_n_robots'), n_robots))
    centro = p.get('rodeo_centro')
    if not (isinstance(centro, list) and len(centro) == 2 and
            all(isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x) for x in centro)):
        errores.append('rodeo_centro debe ser [x, y] (vale %r)' % (centro,))
        centro = None
    R = num('rodeo_radio', 0.0, estricto=True)
    k_r = num('rodeo_k_r', 0.0, estricto=True)
    k_phi = num('rodeo_k_phi', 0.0)
    w0 = num('rodeo_omega0', 0.0)
    v_max = num('rodeo_v_max', 0.0, estricto=True)
    u_min = num('rodeo_u_min', 0.0)
    for clave in ('rodeo_k_w', 'rodeo_w_max', 'rodeo_pose_edad_max'):
        num(clave, 0.0, estricto=True)
    T = num('rodeo_periodo', 0.0, estricto=True)
    if T is not None and T > 0.5:
        errores.append('rodeo_periodo = %g s: el nodo descarta pasos de tiempo > 0.5 s (no controlaria nunca)' % T)
    # Estabilidad del modelo discreto: radial |1 - k_r T| < 1, huecos
    # k_phi * lambda_max * T / (2R) < 2 con lambda_max del ciclo de N robots
    if None not in (k_r, T) and k_r * T >= 2.0:
        errores.append('k_r * periodo = %.2f >= 2: el control radial discreto seria inestable' % (k_r * T))
    if None not in (k_phi, T, R) and R > 0 and n_robots > 2:
        lam_max = 2.0 - 2.0 * math.cos(2.0 * math.pi * (n_robots // 2) / n_robots)
        if k_phi * lam_max * T / (2.0 * R) >= 2.0:
            errores.append('k_phi demasiado alto para el periodo: k_phi*lambda_max*T/(2R) = %.2f >= 2'
                           % (k_phi * lam_max * T / (2.0 * R)))
    if None not in (w0, R, v_max) and w0 * R >= v_max:
        errores.append('omega0*R = %.3f m/s debe ser < v_max = %.3f (si no, no queda margen para repartirse)'
                       % (w0 * R, v_max))
    if None not in (w0, R, u_min) and 0 < w0 * R < u_min:
        print('AVISO: omega0*R = %.3f m/s < u_min = %.3f: en el anillo el giro comun cae en la zona muerta'
              % (w0 * R, u_min))
    if R is not None and n_robots > 1 and 2 * R * math.sin(math.pi / n_robots) < 0.5:
        print('AVISO: con R = %.2f m los vecinos del anillo quedarian a %.2f m (< 0.5 m)'
              % (R, 2 * R * math.sin(math.pi / n_robots)))
    if errores:
        print('Parametros del rodeo invalidos:')
        for e in errores:
            print('  - ' + e)
        sys.exit(1)
    print('Rodeo OK: c=(%g, %g), R=%g m, k_r=%g, k_phi=%g, omega0=%g rad/s'
          % (centro[0], centro[1], R, p['rodeo_k_r'], p['rodeo_k_phi'], w0))
    print('CENTRO=%g,%g' % tuple(centro))


if __name__ == '__main__':
    main()
