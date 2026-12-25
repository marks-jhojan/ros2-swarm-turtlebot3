#!/usr/bin/env python3
"""
comparar_rodeo.py — Compara corridas del rodeo con distintas ganancias y genera la evidencia.

Uso:  python3 comparar_rodeo.py CARPETA_SALIDA  corrida1 corrida2 ...  [--nombre comparativa_rodeo]

  * Cada corrida se etiqueta por sus ganancias EFECTIVAS (config_burger de la corrida):
    "k_r=0.6 k_phi=0.4", "k_r=0.6 k_phi=0 (sin consenso)", ...
  * Comprueba que el resto de la configuracion y las posiciones iniciales coincidan.
  * Recalcula las metricas desde rodeo_serie.csv con metricas.py (no las copia del resumen).
Escribe <nombre>.png (error radial y desuniformidad vs t) y <nombre>.md (tabla por grupo).
"""
import csv
import json
import os
import sys

import numpy as np
import yaml

import metricas
from comparar import con_cortes, interpolar, media_rango

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

YAML_REL = 'movement_pattern/coordination/rodeo_pattern.yaml'
GANANCIAS = ('rodeo_k_r', 'rodeo_k_phi')
METRICAS = [('tiempo_radio_s', 'Radio alcanzado: error radial medio < 0.10 m sostenido 5 s [s]', True),
            ('tiempo_reparto_s', 'Reparto: desuniformidad < 0.15 rad sostenida 5 s [s]', True),
            ('tiempo_convergencia_s', 'Convergencia: ambas condiciones sostenidas 5 s [s]', True),
            ('error_radial_final_m', 'Error radial medio, ultimos 10 s [m]', False),
            ('error_radial_max_un_robot_final_m', 'Peor robot, ultimos 10 s: maximo error radial absoluto [m]', False),
            ('desuniformidad_final_rad', 'Desuniformidad angular, ultimos 10 s [rad] (0 = repartidos)', False),
            ('velocidad_angular_rad_s', 'Giro medido del anillo, ultimos 20 s [rad/s]', False),
            ('distancia_minima_m', 'Distancia minima entre robots en toda la corrida [m]', False),
            ('ciclos_limitados_pct', 'Ciclos con actuador limitado (1) [%]', False),
            ('ciclos_con_proteccion_pct', 'Ciclos con proteccion activa (2) [%]', False)]
NOTAS = ['(1) v o w saturadas, o error de rumbo > 45 grados (el coseno recorta el avance).',
         '(2) la capa de proteccion aviso que esquivaba en los ultimos 0.3 s.',
         'Desuniformidad = desviacion tipica de (hueco angular - 2*pi/5). Referencia: 5 robots juntos en un',
         'punto dan 2.51 rad; la fila de aparicion vista desde el objetivo da 1.73 rad.',
         'Las metricas se RECALCULAN desde rodeo_serie.csv con metricas.py (no se copian del resumen).']


def parametros(carpeta):
    return yaml.safe_load(open(os.path.join(carpeta, 'config_burger', YAML_REL)))['/**']['ros__parameters']


def etiqueta(p):
    texto = 'k_r=%g k_phi=%g' % (p['rodeo_k_r'], p['rodeo_k_phi'])
    return texto + (' (sin consenso)' if p['rodeo_k_phi'] == 0 else '')


def leer(carpeta, radio):
    """Serie (t, [r_i], [phi_i]) y columnas t, error radial, desuniformidad."""
    with open(os.path.join(carpeta, 'rodeo_serie.csv')) as f:
        lector = csv.DictReader(f)
        cr = [c for c in lector.fieldnames if c.startswith('r_robot_')]
        cp = [c for c in lector.fieldnames if c.startswith('phi_robot_')]
        serie = [(float(r['t_sim']), [float(r[c]) for c in cr], [float(r[c]) for c in cp]) for r in lector]
    t = np.array([s[0] for s in serie])
    er = np.array([sum(abs(x - radio) for x in s[1]) / len(s[1]) for s in serie])
    de = np.array([metricas.desuniformidad(s[2]) for s in serie])
    return serie, t, er, de


def main():
    args = sys.argv[1:]
    nombre = 'comparativa_rodeo'
    if '--nombre' in args:
        k = args.index('--nombre')
        nombre = args[k + 1]
        del args[k:k + 2]
    salida, corridas = args[0], args[1:]

    grupos, configs, inicios, curvas = {}, {}, {}, {}
    for c in corridas:
        r = json.load(open(os.path.join(c, 'resumen.json')))
        if r.get('estado') != 'completa' or not os.path.exists(os.path.join(c, 'rodeo_serie.csv')):
            print('se omite (no completa o sin serie): %s' % c)
            continue
        p = parametros(c)
        serie, t, er, de = leer(c, p['rodeo_radio'])
        m = metricas.metricas_rodeo(serie, p['rodeo_radio'])
        viejo = r.get('metricas_algoritmo') or {}
        for clave in ('ciclos_limitados_pct', 'ciclos_con_proteccion_pct'):
            m[clave] = viejo.get(clave)                 # dependen de estado.csv / del observador
        m['distancia_minima_m'] = (r.get('metricas') or {}).get('distancia_minima_global_m')
        r['metricas_algoritmo'] = m
        grupos.setdefault(etiqueta(p), []).append((c, r))
        configs[c] = {k: v for k, v in p.items() if k not in GANANCIAS}
        inicios[c] = [tuple(x[:2]) for x in (r.get('poses_iniciales') or []) if x]
        curvas[c] = (t, er, de)
    referencia = next(iter(configs.values()), {})
    distintas = sorted({k for cfg in configs.values() for k in cfg if cfg.get(k) != referencia.get(k)})
    ref_inicio = next(iter(inicios.values()), [])
    inicio_distinto = [os.path.basename(c) for c, ini in inicios.items() if len(ini) != len(ref_inicio) or
                       any(np.hypot(a[0] - b[0], a[1] - b[1]) > 0.05 for a, b in zip(ini, ref_inicio))]

    # ---- grafica: error radial (arriba) y desuniformidad (abajo); fino = corrida, grueso = promedio ----
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
    malla = np.arange(0.0, max(t[-1] for t, _, _ in curvas.values()) + 0.1, 0.1)
    for k, (nombre_g, lista) in enumerate(grupos.items()):
        color = plt.cm.tab10(k)
        for eje, col, umbral in ((a1, 1, 0.10), (a2, 2, 0.15)):
            pila = []
            for c, _ in lista:
                t, y = curvas[c][0], curvas[c][col]
                eje.plot(*con_cortes(t, y), color=color, lw=0.6, alpha=0.45)
                pila.append(interpolar(malla, t, y))
            pila = np.vstack(pila)
            promedio = np.full(len(malla), np.nan)
            ok = ~np.all(np.isnan(pila), axis=0)
            promedio[ok] = np.nanmean(pila[:, ok], axis=0)
            eje.plot(malla, promedio, color=color, lw=2.2,      # los NaN cortan la linea en los huecos
                     label='%s (n=%d)' % (nombre_g, len(lista)))
            eje.axhline(umbral, ls='--', lw=0.8, color='gray')
    a1.set_ylabel('error radial medio [m]')
    a2.set_ylabel('desuniformidad [rad]')
    a2.set_xlabel('tiempo simulado desde el START [s]')
    a1.set_title('Rodeo: comparacion de ganancias')
    for e in (a1, a2):
        e.grid(True, alpha=0.3)
    a1.legend(fontsize=9)
    fig.tight_layout()
    os.makedirs(salida, exist_ok=True)
    fig.savefig(os.path.join(salida, nombre + '.png'), dpi=120)

    nombres = list(grupos)
    tabla = ['# Rodeo de un objetivo: comparación de ganancias', '',
             'Media [mínimo – máximo] por grupo (%s). Generado por comparar_rodeo.py.' %
             ', '.join('%s: %d corridas' % (n, len(grupos[n])) for n in nombres), '']
    tabla += (['**AVISO: las corridas NO tienen la misma configuración** (difieren: %s).' % ', '.join(distintas), '']
              if distintas else ['Configuración idéntica en todas las corridas salvo k_r y k_phi.', ''])
    tabla += (['**AVISO: posiciones iniciales distintas (> 5 cm)** en: %s.' % ', '.join(inicio_distinto), '']
              if inicio_distinto else ['Mismas posiciones iniciales en todas las corridas (tolerancia 5 cm).', ''])
    tabla += ['| Métrica | ' + ' | '.join(nombres) + ' |', '|---|' + '---|' * len(nombres)]
    for clave, texto, es_tiempo in METRICAS:
        celdas = []
        for n in nombres:
            valores = [(r.get('metricas_algoritmo') or {}).get(clave) for _, r in grupos[n]]
            celda = media_rango(valores)
            if es_tiempo:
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
