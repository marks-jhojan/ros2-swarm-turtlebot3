#!/bin/bash
# =============================================================================
# ensayos_fallo.sh — Ensayos de FALLO con Gazebo: se inyecta un fallo durante una corrida real
# de la formacion (opcion 12) y se comprueba que el sistema reaccione como esta disenado.
#
#   1 perdida_poses : se mata el publicador de /ground_truth (origen de las poses de los robots)
#                     -> los robots publican avisos con velocidad 0 y la mision ABORTA (codigo 4)
#   2 reloj_atras   : /reset_simulation (el reloj vuelve a 0 y los robots a su inicio)
#                     -> la mision ABORTA (codigo 4: el reloj retrocedio)
#   3 obstaculo     : caja en el camino de robot_1 -> la capa de proteccion ACTUA y queda
#                     registrada (ciclos_con_proteccion_pct > 0); la corrida termina
#   4 patron_caido  : se mata el nodo Random Walk de robot_2 (opcion 7) -> la capa de proteccion
#                     publica cero de seguridad y la mision ABORTA (sin drive_command de robot_2)
#   6 sin_lidar     : se mata la capa lidar_layer de robot_2 durante Drive (opcion 5) -> la capa de
#                     proteccion deja de reenviar movimiento (cero de seguridad) y la mision ABORTA
#   7 patron_y_caja : caja delante de robot_2 en Drive y luego se mata su patron -> aunque haya obstaculo,
#                     la proteccion NO evade sin patron: v = w = 0 sostenidos y la mision ABORTA
#   5 reintento     : el primer intento declara "Gazebo no arranco" (codigo 6) a proposito ->
#                     lanzar.sh reintenta y la corrida termina completa (codigo 0, con intento1/)
#
# Uso (en la VM, sin otro Gazebo abierto):  bash proyecto/pruebas/ensayos_fallo.sh [1] [2] [3]
# Resultado: resultados/<fecha>_ensayos/ensayos.md + la carpeta de cada corrida.
# =============================================================================
set -u
AQUI="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"       # .../proyecto/pruebas
WS="$(dirname "$(dirname "$AQUI")")"
LISTA="${*:-1 2 3 4 5 6 7}"
set +u; source /opt/ros/foxy/setup.bash; source "$WS/install/local_setup.bash"; set -u
export ROS_DOMAIN_ID=42 FASTRTPS_DEFAULT_PROFILES_FILE="$WS/proyecto/fastdds_udp.xml"
OUTD="$WS/resultados/$(date +%Y%m%d_%H%M%S)_ensayos"
mkdir -p "$OUTD"
exec > >(tee "$OUTD/salida.log") 2>&1     # salida completa del ejecutor, archivada con la evidencia
echo "| Ensayo | Fallo inyectado | Esperado | Codigo | Estado / motivo | Corrida |" > "$OUTD/ensayos.md"
echo "|---|---|---|---|---|---|" >> "$OUTD/ensayos.md"
FALLOS=0

lanzar() {                       # lanzar <log> <args de lanzar.sh>  (en segundo plano)
  local log=$1; shift
  : > "$OUTD/.ultima"
  LANZAR_NO_INTERACTIVO=1 LANZAR_ANOTAR="$OUTD/.ultima" bash "$WS/proyecto/lanzar.sh" "$@" > "$log" 2>&1 &
  PID=$!
}

esperar_registro() {             # hasta que mision.py confirme el START (max 150 s)
  local k d
  for k in $(seq 1 150); do
    d="$(cat "$OUTD/.ultima" 2>/dev/null)"
    [ -n "$d" ] && grep -q "Registrando" "$d/mision.log" 2>/dev/null && { DIR="$d"; return 0; }
    kill -0 "$PID" 2>/dev/null || return 1
    sleep 1
  done
  return 1
}

reloj_sim() {                    # valor absoluto de /clock en segundos (vacio si no llega en 10 s)
  # rclpy con QoS best effort: compatible con el publicador de Gazebo (la CLI "ros2 topic echo" de Foxy tarda demasiado)
  timeout 12 python3 -c "
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
rclpy.init(); n = rclpy.create_node('ensayo_reloj'); t = []
n.create_subscription(Clock, '/clock', lambda m: t.append(m.clock.sec + m.clock.nanosec * 1e-9), qos_profile_sensor_data)
import time; fin = time.time() + 10
while not t and time.time() < fin: rclpy.spin_once(n, timeout_sec=0.1)
print('%.3f' % t[-1] if t else '')
" 2>/dev/null
}

marcar_inyeccion() {             # justo ANTES de inyectar: reloj simulado y longitud del launch.log
  T_INY="$(reloj_sim)"
  L_INY=$(wc -l < "$DIR/launch.log" 2>/dev/null || echo 0)
  echo "[ensayo] inyeccion en /clock = ${T_INY:-?} s (launch.log linea $L_INY)"
}

PLAZO_HPL=1.0                    # la HPL da por perdidas las entradas sin datos en 1 s (vigilar_entradas)
MARGEN=0.5                       # margen para el primer ciclo de publicacion tras el plazo
MIN_MUESTRAS=25                  # a 10 Hz: al menos 2.5 s de ceros comprobados antes del STOP/aborto

ceros_tras_inyeccion() {         # ceros_tras_inyeccion <carpeta> <robot>: v = w = 0 en TODAS las muestras desde
                                 # (inyeccion + plazo + margen) hasta el final, con datos presentes y finitos
  [ -n "$T_INY" ] || { echo "  sin instante de inyeccion"; return 1; }
  python3 - "$1/senales.csv" "$1/resumen.json" "$2" "$T_INY" "$PLAZO_HPL" "$MARGEN" "$MIN_MUESTRAS" "$L_INY" <<'EOF'
import csv, json, math, sys, os
senales, resumen, robot, t_abs, plazo, margen, minimo, l_iny = sys.argv[1:9]
t0 = json.load(open(resumen))['reloj_sim_en_start_s']          # /clock en el START: t_sim = /clock - t0
desde = float(t_abs) - float(t0) + float(plazo) + float(margen)
filas = [r for r in csv.DictReader(open(senales)) if r['robot'] == robot and float(r['t_sim']) >= desde]
def cero(x):
    if x is None or x.strip() == '':
        return False                                          # dato ausente: no cuenta como cero
    v = float(x)
    return math.isfinite(v) and abs(v) < 1e-3
malas = [r['t_sim'] for r in filas if not (cero(r['cmd_v']) and cero(r['cmd_w']))]
ok = len(filas) >= int(minimo) and not malas
print('  ventana desde t_sim = %.2f s: %d muestras, %d no nulas o ausentes' % (desde, len(filas), len(malas)))
# evidencia del criterio junto a la corrida: permite recalcular la ventana desde senales.csv
json.dump({'robot': robot, 'reloj_inyeccion_s': float(t_abs), 'reloj_sim_en_start_s': t0,
           't_sim_inyeccion_s': round(float(t_abs) - t0, 3), 'plazo_hpl_s': float(plazo), 'margen_s': float(margen),
           't_sim_desde_s': round(desde, 3), 'muestras_min': int(minimo), 'muestras_en_ventana': len(filas),
           't_sim_primera_muestra': float(filas[0]['t_sim']) if filas else None,
           't_sim_ultima_muestra': float(filas[-1]['t_sim']) if filas else None,
           'muestras_no_nulas_o_ausentes': malas, 'launch_log_linea_inyeccion': int(l_iny), 'cumple': ok},
          open(os.path.join(os.path.dirname(senales), 'criterio_ensayo.json'), 'w'), indent=2)
sys.exit(0 if ok else 1)
EOF
}

aviso_tras_inyeccion() {         # aviso_tras_inyeccion <carpeta> <robot>: la HPL DE ESE robot aviso DESPUES de inyectar
  local linea
  linea="$(tail -n +$((L_INY + 1)) "$1/launch.log" \
    | grep -n -m1 "robot_$2.hardware_protection_layer\]: sin .*velocidad cero de seguridad")" || { echo "  sin aviso posterior"; return 1; }
  echo "  aviso posterior (launch.log linea $((L_INY + ${linea%%:*}))): ${linea#*:}" | cut -c1-200
}

anotar() {                       # anotar <n> <fallo> <esperado> <rc> <ok 0/1>
  local motivo
  motivo="$(python3 -c "import json,sys; r=json.load(open(sys.argv[1])); print(r['estado'], '-', r.get('motivo') or '', \
'; proteccion %:', (r.get('metricas_algoritmo') or {}).get('ciclos_con_proteccion_pct'))" "$DIR/resumen.json" 2>/dev/null)"
  echo "| $1 | $2 | $3 | $4 | ${motivo:-sin resumen} | \`$(basename "$DIR")\` |" >> "$OUTD/ensayos.md"
  [ "$5" = 1 ] && echo "OK    ensayo $1: $2" || { echo "FALLA ensayo $1: $2 (rc=$4, $motivo)"; FALLOS=$((FALLOS+1)); }
}

for e in $LISTA; do
  DIR=""; T_INY=""; L_INY=0
  case $e in
  1) lanzar "$OUTD/e1.log" 12 dur=60
     esperar_registro || { echo "FALLA ensayo 1: no arranco"; FALLOS=$((FALLOS+1)); wait $PID; continue; }
     sleep 10
     pkill -f "lib/launch_gazebo/ground_truth_publisher"; echo "[ensayo] publicador de /ground_truth detenido a los ~10 s"
     wait $PID; rc=$?
     ok=0; [ $rc = 4 ] && grep -q "dejo de publicar estado" "$DIR/resumen.json" && ok=1
     anotar 1 "se detiene el publicador de /ground_truth a los ~10 s" "abortar (codigo 4)" $rc $ok ;;
  2) lanzar "$OUTD/e2.log" 12 dur=60
     esperar_registro || { echo "FALLA ensayo 2: no arranco"; FALLOS=$((FALLOS+1)); wait $PID; continue; }
     sleep 10
     ros2 service call /reset_simulation std_srvs/srv/Empty "{}" > /dev/null; echo "[ensayo] /reset_simulation a los ~10 s"
     wait $PID; rc=$?
     ok=0; [ $rc = 4 ] && grep -q "retrocedio" "$DIR/resumen.json" && ok=1
     anotar 2 "/reset_simulation a los ~10 s (reloj vuelve a 0)" "abortar (codigo 4)" $rc $ok ;;
  3) lanzar "$OUTD/e3.log" 12
     esperar_registro || { echo "FALLA ensayo 3: no arranco"; FALLOS=$((FALLOS+1)); wait $PID; continue; }
     ros2 run gazebo_ros spawn_entity.py -entity caja_obstaculo -file "$AQUI/caja_obstaculo.sdf" \
       -x 3.0 -y -0.7 > "$OUTD/e3_caja.log" 2>&1; echo "[ensayo] caja colocada en (3.0, -0.7)"
     wait $PID; rc=$?
     ok=0
     python3 -c "import json,sys; r=json.load(open(sys.argv[1])); \
sys.exit(0 if r['estado']=='completa' and (r['metricas_algoritmo'] or {}).get('ciclos_con_proteccion_pct', 0) > 0 else 1)" \
       "$DIR/resumen.json" && ok=1
     anotar 3 "caja de 0.4 m en (3.0, -0.7), en el camino de robot_1" "proteccion > 0 %, corrida completa" $rc $ok ;;
  4) lanzar "$OUTD/e4.log" 7 dur=40
     esperar_registro || { echo "FALLA ensayo 4: no arranco"; FALLOS=$((FALLOS+1)); wait $PID; continue; }
     sleep 8
     marcar_inyeccion; pkill -f "random_walk.*__ns:=/robot_2"; echo "[ensayo] nodo random_walk de robot_2 detenido a los ~8 s"
     wait $PID; rc=$?
     # desde la caida + 1.5 s hasta el aborto, robot_2 debe tener v = w = 0 en todas sus muestras
     ok=0; [ $rc = 4 ] && grep -q "drive_command robot_2" "$DIR/resumen.json" \
       && aviso_tras_inyeccion "$DIR" 2 && ceros_tras_inyeccion "$DIR" 2 && ok=1
     anotar 4 "se mata el nodo Random Walk de robot_2 a los ~8 s" "cero de seguridad en HPL y abortar (codigo 4)" $rc $ok ;;
  5) : > "$OUTD/.ultima"
     LANZAR_PRUEBA_REINTENTO=1 LANZAR_NO_INTERACTIVO=1 LANZAR_ANOTAR="$OUTD/.ultima" \
       bash "$WS/proyecto/lanzar.sh" 5 dur=15 > "$OUTD/e5.log" 2>&1; rc=$?
     DIR="$(cat "$OUTD/.ultima")"
     ok=0; [ $rc = 0 ] && [ -f "$DIR/intento1/resumen.json" ] && grep -q "gazebo_no_arranco" "$DIR/intento1/resumen.json" && ok=1
     anotar 5 "primer intento forzado a 'Gazebo no arranco' (codigo 6)" "reintento automatico y corrida completa (0)" $rc $ok ;;
  6) lanzar "$OUTD/e6.log" 5 dur=40
     esperar_registro || { echo "FALLA ensayo 6: no arranco"; FALLOS=$((FALLOS+1)); wait $PID; continue; }
     sleep 8
     marcar_inyeccion; pkill -f "lidar_layer.*__ns:=/robot_2"; echo "[ensayo] lidar_layer de robot_2 detenido a los ~8 s"
     wait $PID; rc=$?
     # Drive pide 0.22 m/s a todos: desde la caida + 1.5 s robot_2 debe tener v = w = 0 en todas sus muestras
     ok=0; [ $rc = 4 ] && grep -q "LiDAR" "$DIR/resumen.json" && aviso_tras_inyeccion "$DIR" 2 \
       && ceros_tras_inyeccion "$DIR" 2 && ok=1
     anotar 6 "se mata lidar_layer de robot_2 durante Drive (~8 s)" "cmd_vel de robot_2 = 0 y abortar (codigo 4)" $rc $ok ;;
  7) lanzar "$OUTD/e7.log" 5 dur=40
     esperar_registro || { echo "FALLA ensayo 7: no arranco"; FALLOS=$((FALLOS+1)); wait $PID; continue; }
     ros2 run gazebo_ros spawn_entity.py -entity caja_obstaculo -file "$AQUI/caja_obstaculo.sdf" \
       -x 2.0 -y 0.0 > "$OUTD/e7_caja.log" 2>&1; echo "[ensayo] caja delante de robot_2 en (2.0, 0)"
     sleep 9
     marcar_inyeccion; pkill -f "drive_pattern.*__ns:=/robot_2"; echo "[ensayo] nodo drive_pattern de robot_2 detenido frente a la caja"
     wait $PID; rc=$?
     # con la caja delante la proteccion querria evadir, pero sin patron debe prevalecer el cero
     ok=0; [ $rc = 4 ] && grep -q "drive_command robot_2" "$DIR/resumen.json" && aviso_tras_inyeccion "$DIR" 2 \
       && ceros_tras_inyeccion "$DIR" 2 && ok=1
     anotar 7 "caja delante de robot_2 (Drive) y luego se mata su drive_pattern" "sin evasion: v = w = 0 sostenidos y abortar (4)" $rc $ok ;;
  *) echo "ensayo desconocido: $e" ;;
  esac
done
rm -f "$OUTD/.ultima"
echo; cat "$OUTD/ensayos.md"
echo "----"; [ $FALLOS = 0 ] && echo "TODOS LOS ENSAYOS DE FALLO SE COMPORTAN COMO ESTA DISENADO" || echo "$FALLOS ENSAYO(S) FALLAN"
exit $FALLOS
