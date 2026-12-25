# Rodeo de un objetivo: comparación de ganancias

Media [mínimo – máximo] por grupo (k_r=0.6 k_phi=0.4: 3 corridas, k_r=0.3 k_phi=0.4: 1 corridas, k_r=1 k_phi=0.4: 1 corridas). Generado por comparar_rodeo.py.

Configuración idéntica en todas las corridas salvo k_r y k_phi.

Mismas posiciones iniciales en todas las corridas (tolerancia 5 cm).

| Métrica | k_r=0.6 k_phi=0.4 | k_r=0.3 k_phi=0.4 | k_r=1 k_phi=0.4 |
|---|---|---|---|
| Radio alcanzado: error radial medio < 0.10 m sostenido 5 s [s] | 3/3 lo logran: 19.790 [19.640 – 20.060] | 1/1 lo logran: 25.080 | 1/1 lo logran: 17.450 |
| Reparto: desuniformidad < 0.15 rad sostenida 5 s [s] | 3/3 lo logran: 27.043 [26.870 – 27.380] | 1/1 lo logran: 28.490 | 1/1 lo logran: 26.580 |
| Convergencia: ambas condiciones sostenidas 5 s [s] | 3/3 lo logran: 27.043 [26.870 – 27.380] | 1/1 lo logran: 28.490 | 1/1 lo logran: 26.580 |
| Error radial medio, ultimos 10 s [m] | 0.003 [0.003 – 0.003] | 0.007 | 0.002 |
| Peor robot, ultimos 10 s: maximo error radial absoluto [m] | 0.003 [0.003 – 0.003] | 0.007 | 0.002 |
| Desuniformidad angular, ultimos 10 s [rad] (0 = repartidos) | 0.000 [0.000 – 0.000] | 0.000 | 0.000 |
| Giro medido del anillo, ultimos 20 s [rad/s] | 0.049 [0.049 – 0.050] | 0.050 | 0.048 |
| Distancia minima entre robots en toda la corrida [m] | 0.582 [0.581 – 0.583] | 0.674 | 0.516 |
| Ciclos con actuador limitado (1) [%] | 16.495 [16.461 – 16.525] | 15.735 | 17.018 |
| Ciclos con proteccion activa (2) [%] | 0.000 [0.000 – 0.000] | 0.000 | 0.000 |

(1) v o w saturadas, o error de rumbo > 45 grados (el coseno recorta el avance).
(2) la capa de proteccion aviso que esquivaba en los ultimos 0.3 s.
Desuniformidad = desviacion tipica de (hueco angular - 2*pi/5). Referencia: 5 robots juntos en un
punto dan 2.51 rad; la fila de aparicion vista desde el objetivo da 1.73 rad.
Las metricas se RECALCULAN desde rodeo_serie.csv con metricas.py (no se copian del resumen).

Corridas: `20261109_205550_op14` (k_r=0.6 k_phi=0.4), `20261109_205938_op14` (k_r=0.6 k_phi=0.4), `20261109_210331_op14` (k_r=0.6 k_phi=0.4), `20261109_210720_op14` (k_r=0.3 k_phi=0.4), `20261109_210917_op14` (k_r=1 k_phi=0.4)
