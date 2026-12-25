#!/usr/bin/env python3
"""
generar_evidencias.py — Reune la ultima corrida COMPLETA de cada opcion y genera evidencia.

Uso 1 (evidencia de un entregable):  python3 generar_evidencias.py E1 1 2 3 4 5 6 7 8 9 10
Uso 2 (resumen de una secuencia):    python3 generar_evidencias.py --secuencia resultados/<fecha>_secuencia
   lee corridas.txt de esa carpeta y escribe ahi resumen_secuencia.md y mosaico.png.
Uso 1 crea en docs/evidencias/<E>/ (dentro del repositorio):
  opNN/            copia completa de la corrida (CSV, resumen, config, parametros, graficas, logs)
  mosaico.png      trayectorias de todas las opciones
  ../<E>_validacion.md   tabla generada desde los resumen.json (ningun numero escrito a mano)
"""
import glob
import json
import os
import shutil
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.image as mpimg  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DOCS = os.path.join(WS, 'docs', 'evidencias')
NOMBRES = {1: 'Aggregation', 2: 'Attraction', 3: 'Attraction 2', 4: 'Dispersion', 5: 'Drive',
           6: 'Minimalist Flocking', 7: 'Random Walk', 8: 'Discussed Dispersion', 9: 'Voter Model',
           10: 'Majority Rule', 11: 'Formacion P', 12: 'Formacion PI', 13: 'Comparativa P vs PI',
           14: 'Rodeo', 15: 'Rodeo sin consenso angular'}


def f(x, fmt='%.2f'):
    return '-' if x is None else fmt % x


def ultima(op, estado='completa'):
    """Carpeta mas reciente de la opcion con el estado pedido."""
    base = os.path.join(WS, 'resultados', '*_op%d' % op)
    candidatas = glob.glob(base) + glob.glob(base + '_*')     # '_op1' no debe encontrar '_op10'
    for d in sorted(candidatas, key=os.path.basename, reverse=True):
        try:
            if json.load(open(os.path.join(d, 'resumen.json')))['estado'] == estado:
                return d
        except (OSError, ValueError, KeyError):
            continue
    return None


ENCABEZADO = ['| # | Patrón | Corrida | Commit | Estado | Dur. sim [s] | RTF | Muestreo [Hz] | Dist. mín. [m] '
              '| Radio ini→fin [m] | Mayoría | Parada |',
              '|---|---|---|---|---|---|---|---|---|---|---|---|']


def fila(op, d):
    """Fila de la tabla para la corrida guardada en la carpeta d."""
    r = json.load(open(os.path.join(d, 'resumen.json')))
    m = r['metricas']
    return '| %d | %s | `%s` | %s | %s | %s | %s | %s | %s | %s → %s | %s | %s |' % (
        op, NOMBRES.get(op, '?'), os.path.basename(d), (r.get('version') or {}).get('commit'), r['estado'],
        f(r.get('duracion_registrada_sim_s'), '%.1f'), f(r.get('factor_tiempo_real')),
        f(r.get('frecuencia_muestreo_efectiva_hz'), '%.1f'), f(m['distancia_minima_global_m']),
        f(m['radio_grupo_inicial_m']), f(m['radio_grupo_final_m']), f(m['fraccion_mayoria_final']),
        r.get('parada'))


def mosaico(pares, salida):
    """pares = [(op, carpeta)]: una imagen con las trayectorias de todas las corridas."""
    columnas = min(5, max(1, len(pares)))
    filas_img = (len(pares) + columnas - 1) // columnas
    fig, ejes = plt.subplots(filas_img, columnas, figsize=(4 * columnas, 4.2 * filas_img), squeeze=False)
    ejes = ejes.flatten()
    for e in ejes:
        e.axis('off')
    for k, (op, d) in enumerate(pares):
        img = os.path.join(d, 'trayectorias.png')
        if d and os.path.exists(img):
            ejes[k].imshow(mpimg.imread(img))
        ejes[k].set_title('%d) %s' % (op, NOMBRES.get(op, '?')), fontsize=12)
    fig.tight_layout()
    fig.savefig(salida, dpi=80)
    plt.close(fig)


def resumen_secuencia(carpeta):
    """Tabla y mosaico de una secuencia lanzada con lanzar.sh todos / 1-4 / 2,5,9."""
    lineas = open(os.path.join(carpeta, 'corridas.txt')).read().split('\n')[1:]
    pares = []
    tabla = ['# Secuencia `%s`' % os.path.basename(carpeta), '',
             'Estado = resultado de la mision; Launcher = codigo de salida de lanzar.sh '
             '(0 ok, 4 abortada o con residuos, 6 Gazebo no arranco, 130 Ctrl+C).', '',
             ENCABEZADO[0] + ' Launcher |', ENCABEZADO[1] + '---|']
    for linea in lineas:
        partes = linea.split()
        if len(partes) < 2:
            continue
        op, rc = int(partes[0]), partes[-1]
        d = partes[1] if len(partes) == 3 else ''
        if d and os.path.exists(os.path.join(d, 'resumen.json')):
            tabla.append(fila(op, d) + ' %s |' % rc)
            pares.append((op, d))
        else:
            tabla.append('| %d | %s | (sin datos) | | | | | | | | | | %s |' % (op, NOMBRES.get(op, '?'), rc))
    open(os.path.join(carpeta, 'resumen_secuencia.md'), 'w').write('\n'.join(tabla) + '\n')
    if pares:
        mosaico(pares, os.path.join(carpeta, 'mosaico.png'))
    print('\n'.join(tabla))


def main():
    if sys.argv[1] == '--secuencia':
        return resumen_secuencia(sys.argv[2])
    etiqueta, ops = sys.argv[1], [int(x) for x in sys.argv[2:]]
    destino = os.path.join(DOCS, etiqueta)
    os.makedirs(destino, exist_ok=True)
    filas = ['# %s — Validación (generada automáticamente desde resumen.json)' % etiqueta, ''] + ENCABEZADO
    pares = []
    for op in ops:
        d = ultima(op)
        if d is None:
            filas.append('| %d | %s | FALTA | | | | | | | | | |' % (op, NOMBRES.get(op, '?')))
            continue
        filas.append(fila(op, d))
        pares.append((op, d))
        copia = os.path.join(destino, 'op%02d' % op)
        if os.path.exists(copia):
            shutil.rmtree(copia)
        shutil.copytree(d, copia)
    mosaico(pares, os.path.join(destino, 'mosaico.png'))
    # Corrida interrumpida mas reciente (prueba de Ctrl+C), si existe
    for op in ops:
        d = ultima(op, 'interrumpida')
        if d:
            r = json.load(open(os.path.join(d, 'resumen.json')))
            copia = os.path.join(destino, 'ctrl_c_op%02d' % op)
            if os.path.exists(copia):
                shutil.rmtree(copia)
            shutil.copytree(d, copia)
            filas += ['', 'Prueba de Ctrl+C: `%s` → estado `%s`, parada `%s`, %.1f s simulados '
                      '(detalle en `ctrl_c_op%02d/`).' % (os.path.basename(d), r['estado'], r.get('parada'),
                                                         r.get('duracion_registrada_sim_s') or 0, op)]
            break
    salida = os.path.join(DOCS, '%s_validacion.md' % etiqueta)
    open(salida, 'w').write('\n'.join(filas) + '\n')
    print('\n'.join(filas))


if __name__ == '__main__':
    main()
