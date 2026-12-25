#!/usr/bin/env python3
"""
comparar.py — Compara corridas de la formacion con distintas ganancias y genera la evidencia.

Uso:  python3 comparar.py CARPETA_SALIDA  corrida1 corrida2 ...  [--nombre comparativa_P_vs_PI]

  * Cada corrida se etiqueta por sus ganancias EFECTIVAS (leidas de su config_burger), no por
    el numero de opcion:  ki = 0 -> "P kp=0.5";  ki > 0 -> "PI kp=0.5 ki=0.1".
  * Comprueba que el resto de la configuracion (geometria, grafo, tiempos, limites) sea igual
    en todas las corridas; si no, lo avisa en la tabla.
  * Alinea las curvas por el inicio de AVANZAR y las interpola a una malla comun de 0.1 s
    antes de promediar (las corridas no muestrean exactamente en los mismos instantes).
Escribe <nombre>.png (E(t): fino = cada corrida, grueso = promedio) y <nombre>.md (tabla:
media [minimo - maximo] por grupo).
"""
import csv
import json
import os
import sys

import numpy as np
import yaml

import metricas

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

YAML_REL = 'movement_pattern/coordination/formacion_lider_pattern.yaml'
GANANCIAS = ('formacion_kp', 'formacion_ki')
# (clave, texto, es_un_tiempo_que_puede_no_alcanzarse)
METRICAS = [('tiempo_formacion_s', 'Formacion en FORMAR: E < 0.15 m sostenido 3 s [s desde el inicio]', True),
            ('error_fin_formar_m', 'Error al terminar FORMAR [m]', False),
            ('error_seguimiento_m', 'Error de seguimiento (media de los ultimos 15 s de AVANZAR) [m]', False),
            ('sobrepaso_m', 'Sobrepaso al detenerse (max q_x, + = se paso de su puesto) [m]', False),
            ('tiempo_recuperacion_s', 'Recuperacion tras DETENER: E < 0.15 m sostenido 3 s [s desde la parada]', True),
            ('error_final_m', 'Error final (media de los ultimos 5 s) [m]', False),
            ('error_maximo_un_robot_m', 'Error maximo de un robot en toda la corrida [m]', False),
            ('ciclos_limitados_pct', 'Ciclos con actuador limitado (1) [%]', False),
            ('ciclos_con_proteccion_pct', 'Ciclos con proteccion activa (2) [%]', False)]
NOTAS = ['(1) v o w saturadas, o error de rumbo > 45 grados (el coseno recorta el avance).',
         '(2) la capa de proteccion aviso que esquivaba en los ultimos 0.3 s.',
         'Las metricas se RECALCULAN desde formacion_serie.csv con metricas.py (no se copian del resumen).']
HUECO_MAX = 0.5        # [s] si entre dos muestras pasa mas, no se interpola a traves del hueco


def parametros(carpeta):
    return yaml.safe_load(open(os.path.join(carpeta, 'config_burger', YAML_REL)))['/**']['ros__parameters']


def etiqueta(p):
    kp, ki = p['formacion_kp'], p['formacion_ki']
    return 'P kp=%g' % kp if ki == 0 else 'PI kp=%g ki=%g' % (kp, ki)


def leer_serie(carpeta):
    with open(os.path.join(carpeta, 'formacion_serie.csv')) as f:
        filas = list(csv.DictReader(f))
    t = np.array([float(r['t_sim']) for r in filas])
    E = np.array([float(r['E']) for r in filas])
    fases = [r['fase'] for r in filas]
    t_avanzar = next((t[k] for k, f in enumerate(fases) if f == 'AVANZAR'), None)
    return t, E, t_avanzar


def metricas_desde_csv(carpeta, resumen):
    """Recalcula las metricas de la formacion a partir de los datos crudos de la corrida."""
    with open(os.path.join(carpeta, 'formacion_serie.csv')) as f:
        lector = csv.DictReader(f)
        columnas_qx = [c for c in lector.fieldnames if c.startswith('qx_')]
        serie = [(float(r['t_sim']), r['fase'], float(r['E']), [float(r[c]) for c in columnas_qx]) for r in lector]
    viejo = resumen.get('metricas_algoritmo') or {}
    m = metricas.metricas_formacion(serie)
    for clave in ('ciclos_limitados_pct', 'ciclos_con_proteccion_pct', 'error_maximo_un_robot_m'):
        m[clave] = viejo.get(clave)                 # dependen de estado.csv / del observador
    return m


def interpolar(malla, t, E):
    """Interpola E en la malla, dejando NaN fuera del rango y dentro de huecos > HUECO_MAX."""
    y = np.interp(malla, t, E)
    k = np.clip(np.searchsorted(t, malla), 1, len(t) - 1)
    hueco = (t[k] - t[k - 1]) > HUECO_MAX
    return np.where((malla < t[0]) | (malla > t[-1]) | hueco, np.nan, y)


def con_cortes(t, y):
    """Inserta NaN donde entre dos muestras pasan mas de HUECO_MAX s: la linea se corta ahi."""
    t, y = np.asarray(t, float), np.asarray(y, float)
    k = np.where(np.diff(t) > HUECO_MAX)[0] + 1
    return np.insert(t, k, np.nan), np.insert(y, k, np.nan)


def media_rango(valores):
    v = [x for x in valores if isinstance(x, (int, float))]
    if not v:
        return 'no se alcanza' if valores else '-'
    return '%.3f [%.3f – %.3f]' % (sum(v) / len(v), min(v), max(v)) if len(v) > 1 else '%.3f' % v[0]


def main():
    args = sys.argv[1:]
    nombre = 'comparativa_P_vs_PI'
    if '--nombre' in args:
        k = args.index('--nombre')
        nombre = args[k + 1]
        del args[k:k + 2]
    salida, corridas = args[0], args[1:]

    grupos, configs, inicios = {}, {}, {}
    for c in corridas:
        r = json.load(open(os.path.join(c, 'resumen.json')))
        if r.get('estado') != 'completa' or not os.path.exists(os.path.join(c, 'formacion_serie.csv')):
            print('se omite (no completa o sin serie): %s' % c)
            continue
        p = parametros(c)
        r['metricas_algoritmo'] = metricas_desde_csv(c, r)
        grupos.setdefault(etiqueta(p), []).append((c, r))
        configs[c] = {k: v for k, v in p.items() if k not in GANANCIAS}
        inicios[c] = [tuple(x[:2]) for x in (r.get('poses_iniciales') or []) if x]
    referencia = next(iter(configs.values()), {})
    distintas = sorted({k for cfg in configs.values() for k in cfg if cfg.get(k) != referencia.get(k)})
    ref_inicio = next(iter(inicios.values()), [])
    inicio_distinto = [os.path.basename(c) for c, ini in inicios.items() if len(ini) != len(ref_inicio) or
                       any(np.hypot(a[0] - b[0], a[1] - b[1]) > 0.05 for a, b in zip(ini, ref_inicio))]

    fig, eje = plt.subplots(figsize=(9, 4.5))
    fin = max(leer_serie(c)[0][-1] for lista in grupos.values() for c, _ in lista) + 5.0
    malla = np.arange(0.0, fin, 0.1)                 # malla comun hasta el final de la corrida mas larga
    t_formar = referencia.get('formacion_t_formar', 15.0)
    t_avanzar = referencia.get('formacion_t_avanzar', 45.0)
    for k, (nombre_g, lista) in enumerate(grupos.items()):
        color = plt.cm.tab10(k)
        curvas = []
        for c, _ in lista:
            t, E, t_av = leer_serie(c)
            if t_av is not None:
                t = t - t_av + t_formar               # alinear por el inicio de AVANZAR
            eje.plot(*con_cortes(t, E), color=color, lw=0.6, alpha=0.45)
            curvas.append(interpolar(malla, t, E))
        pila = np.vstack(curvas)
        validos = ~np.all(np.isnan(pila), axis=0)       # instantes con al menos una corrida
        promedio = np.full(len(malla), np.nan)
        promedio[validos] = np.nanmean(pila[:, validos], axis=0)
        eje.plot(malla, promedio, color=color, lw=2.2,         # los NaN cortan la linea en los huecos
                 label='%s (n=%d)' % (nombre_g, len(lista)))
    for t_fase, texto in ((t_formar, 'AVANZAR'), (t_formar + t_avanzar, 'DETENER')):
        eje.axvline(t_fase, color='gray', ls=':', lw=1)
        eje.text(t_fase, eje.get_ylim()[1] * 0.95, ' ' + texto, fontsize=8, color='gray')
    eje.axhline(0.15, ls='--', lw=0.8, color='gray')
    eje.set_xlabel('tiempo simulado [s] (alineado por el inicio de AVANZAR)')
    eje.set_ylabel('E(t) = media |q_i| [m]')
    eje.set_title('Formacion con lider: comparacion de ganancias')
    eje.grid(True, alpha=0.3)
    eje.legend(fontsize=9)
    fig.tight_layout()
    os.makedirs(salida, exist_ok=True)
    fig.savefig(os.path.join(salida, nombre + '.png'), dpi=120)

    nombres = list(grupos)
    tabla = ['# Formación con líder: comparación de ganancias', '',
             'Media [mínimo – máximo] por grupo (%s). Generado por comparar.py desde resumen.json.' %
             ', '.join('%s: %d corridas' % (n, len(grupos[n])) for n in nombres), '']
    if distintas:
        tabla += ['**AVISO: las corridas NO tienen la misma configuración** (difieren: %s).' % ', '.join(distintas), '']
    else:
        tabla += ['Configuración idéntica en todas las corridas salvo las ganancias.', '']
    if inicio_distinto:
        tabla += ['**AVISO: posiciones iniciales distintas (> 5 cm)** en: %s.' % ', '.join(inicio_distinto), '']
    else:
        tabla += ['Mismas posiciones iniciales en todas las corridas (tolerancia 5 cm).', '']
    tabla += ['| Métrica | ' + ' | '.join(nombres) + ' |', '|---|' + '---|' * len(nombres)]
    for clave, texto, es_tiempo in METRICAS:
        celdas = []
        for n in nombres:
            valores = [(r.get('metricas_algoritmo') or {}).get(clave) for _, r in grupos[n]]
            celda = media_rango(valores)
            if es_tiempo:                            # cuantas corridas lo lograron
                logradas = sum(v is not None for v in valores)
                celda = '%d/%d lo logran' % (logradas, len(valores)) + ('' if not logradas else ': ' + celda)
            celdas.append(celda)
        tabla.append('| %s | %s |' % (texto, ' | '.join(celdas)))
    tabla += [''] + NOTAS + ['', 'Corridas: ' + ', '.join('`%s` (%s)' % (os.path.basename(c), n)
                                           for n in nombres for c, _ in grupos[n])]
    open(os.path.join(salida, nombre + '.md'), 'w').write('\n'.join(tabla) + '\n')
    print('\n'.join(tabla))


if __name__ == '__main__':
    main()
