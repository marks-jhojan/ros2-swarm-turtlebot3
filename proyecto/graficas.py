"""
graficas.py — Genera las figuras de una corrida (las llama mision.py al terminar).

trayectorias.png : recorrido x-y de cada robot (o = inicio, x = final)
metricas.png     : distancia minima entre robots y radio del grupo vs tiempo
                   (+ fraccion de mayoria si es un patron de votacion)
"""
import os

import matplotlib
matplotlib.use('Agg')                  # sin ventana: solo guarda archivos
import matplotlib.pyplot as plt  # noqa: E402


def guardar(carpeta, trayectorias, serie, votacion):
    # ---- trayectorias ----
    fig, ax = plt.subplots(figsize=(6, 6))
    for i, tr in enumerate(trayectorias):
        if not tr:
            continue
        xs = [p[0] for p in tr]
        ys = [p[1] for p in tr]
        if len(tr[0]) > 2:                                       # (x, y, t): cortar en los huecos
            _, xc, yc = cortar([p[2] for p in tr], xs, ys)
        else:
            xc, yc = xs, ys
        linea, = ax.plot(xc, yc, label='robot_%d' % i)
        ax.plot(xs[0], ys[0], 'o', color=linea.get_color())     # inicio
        ax.plot(xs[-1], ys[-1], 'x', color=linea.get_color())   # final
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.set_aspect('equal', adjustable='datalim')
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8)
    ax.set_title('Trayectorias (o inicio, x final)')
    fig.tight_layout()
    fig.savefig(os.path.join(carpeta, 'trayectorias.png'), dpi=120)
    plt.close(fig)

    # ---- metricas vs tiempo ----
    if not serie:
        return
    t = [s[0] for s in serie]
    filas = 3 if votacion else 2
    fig, ejes = plt.subplots(filas, 1, figsize=(7, 2.4 * filas), sharex=True)
    ejes[0].plot(*cortar(t, [s[1] for s in serie]))
    ejes[0].axhline(0.25, ls='--', lw=0.8, color='gray')        # umbral de contacto probable
    ejes[0].set_ylabel('dist. minima [m]')
    ejes[1].plot(*cortar(t, [s[2] for s in serie]))
    ejes[1].set_ylabel('radio grupo [m]')
    if votacion:
        ejes[2].plot(*cortar(t, [s[3] for s in serie]))
        ejes[2].set_ylabel('fraccion mayoria')
        ejes[2].set_ylim(0, 1.05)
    ejes[-1].set_xlabel('tiempo simulado [s]')
    for e in ejes:
        e.grid(True, alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(carpeta, 'metricas.png'), dpi=120)
    plt.close(fig)


HUECO_MAX = 0.5          # [s] si entre dos muestras pasa mas, la linea se corta (no se inventan datos)


def cortar(t, *series):
    """Inserta NaN donde entre dos muestras pasan mas de HUECO_MAX s: matplotlib corta la linea ahi.
    Devuelve (t, serie1, serie2, ...) con los cortes insertados."""
    nan = float('nan')
    salida = [[] for _ in range(len(series) + 1)]
    for k in range(len(t)):
        if k and t[k] - t[k - 1] > HUECO_MAX:
            for lista in salida:
                lista.append(nan)
        salida[0].append(t[k])
        for lista, serie in zip(salida[1:], series):
            lista.append(serie[k])
    return salida


COLORES_FASE = {'FORMAR': '#dbe9f6', 'AVANZAR': '#fdebd0', 'DETENER': '#e2f0d9'}


def sombrear_fases(eje, tiempos, fases):
    """Pinta el fondo segun la fase del lider (FORMAR / AVANZAR / DETENER)."""
    inicio = 0
    for k in range(1, len(fases) + 1):
        if k == len(fases) or fases[k] != fases[inicio]:
            eje.axvspan(tiempos[inicio], tiempos[k - 1], color=COLORES_FASE.get(fases[inicio], '#eeeeee'),
                        alpha=0.8, lw=0, label=fases[inicio])
            inicio = k


def formacion(carpeta, serie, ids):
    """formacion.png: error de formacion E(t) y retraso q_x de cada seguidor, con las fases del lider."""
    if not serie:
        return
    t = [s[0] for s in serie]
    fases = [s[1] for s in serie]
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
    sombrear_fases(a1, t, fases)
    a1.plot(*cortar(t, [s[2] for s in serie]), color='k', lw=1.5)
    a1.axhline(0.15, ls='--', lw=0.8, color='gray')
    a1.set_ylabel('E(t) = media |q_i| [m]')
    manejadores, etiquetas = a1.get_legend_handles_labels()
    unicos = dict(zip(etiquetas, manejadores))
    a1.legend(unicos.values(), unicos.keys(), fontsize=8, loc='upper right')
    sombrear_fases(a2, t, fases)
    for k in range(len(serie[0][3])):
        a2.plot(*cortar(t, [s[3][k] for s in serie]), lw=1, label='robot_%d' % ids[k])
    a2.axhline(0.0, lw=0.8, color='gray')
    a2.set_ylabel('q_x [m] (+ adelantado)')
    a2.legend(fontsize=8, loc='upper right')
    a2.set_xlabel('tiempo simulado [s]')
    for e in (a1, a2):
        e.grid(True, alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(carpeta, 'formacion.png'), dpi=120)
    plt.close(fig)


def rodeo(carpeta, serie, radio, centro):
    """rodeo.png: (1) recorrido x-y con el circulo objetivo, (2) error radial y (3) desuniformidad vs t.

    serie = [(t, [r_i], [phi_i], [(x_i, y_i)]), ...]
    """
    if not serie or radio is None:
        return
    import math
    import metricas
    t = [s[0] for s in serie]
    fig = plt.figure(figsize=(11, 5.5))
    xy = fig.add_subplot(1, 2, 1)
    n = len(serie[0][3])
    for i in range(n):
        xs = [s[3][i][0] for s in serie]
        ys = [s[3][i][1] for s in serie]
        _, xc, yc = cortar(t, xs, ys)                # sin unir tramos separados por un hueco
        linea, = xy.plot(xc, yc, lw=1, label='robot_%d' % i)
        xy.plot(xs[0], ys[0], 'o', color=linea.get_color())
        xy.plot(xs[-1], ys[-1], 'x', color=linea.get_color(), ms=9, mew=2)
    if centro is not None:
        ang = [2 * math.pi * k / 200 for k in range(201)]
        xy.plot([centro[0] + radio * math.cos(a) for a in ang], [centro[1] + radio * math.sin(a) for a in ang],
                'k--', lw=1, label='R = %.2f m' % radio)
        xy.plot(centro[0], centro[1], 'k*', ms=12, label='objetivo')
    xy.set_aspect('equal', adjustable='datalim')
    xy.set_xlabel('x [m]')
    xy.set_ylabel('y [m]')
    xy.set_title('Recorrido (o inicio, x final)')
    xy.grid(True, alpha=0.3)
    xy.legend(fontsize=7, loc='upper left')

    e1 = fig.add_subplot(2, 2, 2)
    e1.plot(*cortar(t, [sum(abs(r - radio) for r in s[1]) / len(s[1]) for s in serie]), 'k', lw=1.5, label='media')
    e1.plot(*cortar(t, [max(abs(r - radio) for r in s[1]) for s in serie]), color='tab:red', lw=0.8,
            label='peor robot')
    e1.axhline(0.10, ls='--', lw=0.8, color='gray')
    e1.set_ylabel('|r_i - R| [m]')
    e1.legend(fontsize=8)
    e2 = fig.add_subplot(2, 2, 4, sharex=e1)
    e2.plot(*cortar(t, [metricas.desuniformidad(s[2]) for s in serie]), 'k', lw=1.5)
    e2.axhline(0.15, ls='--', lw=0.8, color='gray')
    e2.set_ylabel('desuniformidad [rad]')
    e2.set_xlabel('tiempo simulado [s]')
    for e in (e1, e2):
        e.grid(True, alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(carpeta, 'rodeo.png'), dpi=120)
    plt.close(fig)
