# Formación con líder: comparación de ganancias

Media [mínimo – máximo] por grupo (P kp=0.5: 3 corridas, PI kp=0.5 ki=0.1: 3 corridas). Generado por comparar.py desde resumen.json.

Configuración idéntica en todas las corridas salvo las ganancias.

Mismas posiciones iniciales en todas las corridas (tolerancia 5 cm).

| Métrica | P kp=0.5 | PI kp=0.5 ki=0.1 |
|---|---|---|
| Formacion en FORMAR: E < 0.15 m sostenido 3 s [s desde el inicio] | 0/3 lo logran | 1/3 lo logran: 11.860 |
| Error al terminar FORMAR [m] | 0.144 [0.143 – 0.144] | 0.089 [0.085 – 0.092] |
| Error de seguimiento (media de los ultimos 15 s de AVANZAR) [m] | 0.599 [0.599 – 0.600] | 0.016 [0.016 – 0.016] |
| Sobrepaso al detenerse (max q_x, + = se paso de su puesto) [m] | -0.065 [-0.067 – -0.064] | 0.405 [0.401 – 0.408] |
| Recuperacion tras DETENER: E < 0.15 m sostenido 3 s [s desde la parada] | 3/3 lo logran: 7.107 [7.030 – 7.150] | 3/3 lo logran: 13.803 [13.690 – 13.880] |
| Error final (media de los ultimos 5 s) [m] | 0.085 [0.082 – 0.088] | 0.037 [0.035 – 0.040] |
| Error maximo de un robot en toda la corrida [m] | 2.127 [2.127 – 2.127] | 2.127 [2.127 – 2.127] |
| Ciclos con actuador limitado (1) [%] | 9.060 [9.031 – 9.074] | 12.782 [12.688 – 12.876] |
| Ciclos con proteccion activa (2) [%] | 0.000 [0.000 – 0.000] | 0.000 [0.000 – 0.000] |

(1) v o w saturadas, o error de rumbo > 45 grados (el coseno recorta el avance).
(2) la capa de proteccion aviso que esquivaba en los ultimos 0.3 s.
Las metricas se RECALCULAN desde formacion_serie.csv con metricas.py (no se copian del resumen).

Corridas: `20261109_200728_op11` (P kp=0.5), `20261109_200917_op11` (P kp=0.5), `20261109_201109_op11` (P kp=0.5), `20261109_201304_op12` (PI kp=0.5 ki=0.1), `20261109_201459_op12` (PI kp=0.5 ki=0.1), `20261109_201654_op12` (PI kp=0.5 ki=0.1)
