#!/usr/bin/env python3
"""
validar_formacion.py — Revisa el YAML de la formacion ANTES de lanzar (lo llama lanzar.sh).

Uso:  python3 validar_formacion.py <yaml> <n_robots>
Si todo esta bien imprime 'LIDER=<id>' y sale con 0. Si algo esta mal, imprime cada error y
sale con 2 (asi un cambio de parametro equivocado no tumba el nodo).

Comprueba: tipos y valores finitos, rangos de ganancias y limites, desplazamientos de los
n robots, aristas validas y que todo seguidor llegue a un robot anclado al lider
(eso hace que H = L + B sea definida positiva: condicion del analisis de estabilidad).
"""
import math
import sys

import yaml


def main():
    ruta, n = sys.argv[1], int(sys.argv[2])
    p = yaml.safe_load(open(ruta))['/**']['ros__parameters']
    errores, avisos = [], []

    def numero(clave, minimo=None, maximo=None, abierto_min=False):
        v = p.get(clave)
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
            errores.append('%s debe ser un numero finito (es %r)' % (clave, v))
            return None
        if minimo is not None and (v <= minimo if abierto_min else v < minimo):
            errores.append('%s = %s debe ser %s %s' % (clave, v, '>' if abierto_min else '>=', minimo))
        if maximo is not None and v > maximo:
            errores.append('%s = %s debe ser <= %s' % (clave, v, maximo))
        return v

    if p.get('formacion_n_robots') != n:
        errores.append('formacion_n_robots = %r, pero se lanzan %d robots' % (p.get('formacion_n_robots'), n))
    lider = p.get('formacion_lider')
    if not isinstance(lider, int) or not 0 <= lider < n:
        errores.append('formacion_lider = %r debe ser un entero entre 0 y %d' % (lider, n - 1))
        lider = None

    d = p.get('formacion_desplazamientos')
    if not isinstance(d, list) or len(d) != 2 * n or not all(
            isinstance(x, (int, float)) and math.isfinite(x) for x in d):
        errores.append('formacion_desplazamientos debe ser una lista de %d numeros [dx0, dy0, ...]' % (2 * n))
    elif lider is not None and (d[2 * lider], d[2 * lider + 1]) != (0.0, 0.0):
        errores.append('el desplazamiento del lider (robot_%d) debe ser [0, 0]' % lider)

    # Grafo: aristas a-b entre seguidores, anclados y conectividad hacia un anclado
    vecinos = {i: set() for i in range(n)}
    try:
        for arista in filter(None, str(p.get('formacion_vecinos', '')).split(',')):
            a, b = (int(x) for x in arista.split('-'))
            if a == b or not (0 <= a < n and 0 <= b < n) or lider in (a, b):
                raise ValueError(arista)
            vecinos[a].add(b)
            vecinos[b].add(a)
        anclados = {int(x) for x in filter(None, str(p.get('formacion_anclados', '')).split(','))}
        if not anclados or any(not 0 <= a < n or a == lider for a in anclados):
            raise ValueError('anclados')
        alcanzan = set(anclados)                       # busqueda en anchura desde los anclados
        pendientes = list(anclados)
        while pendientes:
            for j in vecinos[pendientes.pop()]:
                if j not in alcanzan:
                    alcanzan.add(j)
                    pendientes.append(j)
        sin_camino = [i for i in range(n) if i != lider and i not in alcanzan]
        if sin_camino:
            errores.append('los robots %s no llegan a ningun anclado: H no seria definida positiva' % sin_camino)
    except ValueError as e:
        errores.append('grafo invalido (%s): formacion_vecinos = "a-b,c-d" y formacion_anclados = "i,j" '
                       'entre seguidores 0..%d sin el lider' % (e, n - 1))

    kp = numero('formacion_kp', 0.0, abierto_min=True)
    ki = numero('formacion_ki', 0.0)
    z_max = numero('formacion_z_max', 0.0, abierto_min=True)
    numero('formacion_k_w', 0.0, abierto_min=True)
    v_max = numero('formacion_v_max', 0.0, 0.22, abierto_min=True)       # limite del TurtleBot3 Burger
    numero('formacion_w_max', 0.0, 2.84, abierto_min=True)
    v_lider = numero('formacion_v_lider', 0.0)
    numero('formacion_t_formar', 0.0, abierto_min=True)
    numero('formacion_t_avanzar', 0.0)
    numero('formacion_periodo', 0.0, 0.5, abierto_min=True)
    numero('formacion_pose_edad_max', 0.0, abierto_min=True)
    numero('formacion_u_min', 0.0)
    if None not in (v_lider, v_max) and v_lider >= v_max:
        errores.append('formacion_v_lider (%s) debe ser menor que formacion_v_max (%s): los seguidores '
                       'deben poder alcanzar al lider' % (v_lider, v_max))
    if None not in (ki, z_max, v_lider) and ki > 0 and ki * z_max < v_lider:
        avisos.append('ki*z_max = %.3f < v_lider = %.3f: el integral no podra aportar toda la velocidad '
                      'del lider (quedara error en AVANZAR)' % (ki * z_max, v_lider))
    if kp is not None and kp > 2.0:
        avisos.append('kp = %s es alto: con periodo 0.1 s y saturacion pueden aparecer oscilaciones' % kp)

    for a in avisos:
        print('AVISO: ' + a)
    if errores:
        for e in errores:
            print('ERROR: ' + e)
        sys.exit(2)
    print('LIDER=%d' % lider)


if __name__ == '__main__':
    main()
