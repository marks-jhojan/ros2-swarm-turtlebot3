#!/bin/bash
# =============================================================================
# lanzar.sh — Launcher de los patrones y algoritmos (ROS2swarm, 5 robots)
#
#   ./lanzar.sh                       menu interactivo
#   ./lanzar.sh 7                     lanza la opcion 7 (Random Walk) 60 s
#   ./lanzar.sh 4 dur=90              opcion 4 durante 90 s simulados
#   ./lanzar.sh 5 drive_linear=0.1    cambia un parametro del YAML del patron (solo esta corrida)
#   ./lanzar.sh --lista               imprime las opciones y sale
#   ./lanzar.sh 14 rodeo_k_r=0.3      rodeo con otra ganancia radial (barrido)
#
#   SECUENCIAS (varios patrones seguidos, cada uno reinicia Gazebo = mismas condiciones iniciales):
#   ./lanzar.sh todos                 los 10 patrones, uno tras otro
#   ./lanzar.sh 1-4 dur=30            Aggregation..Dispersion, 30 s cada uno
#   ./lanzar.sh 2,5,9                 solo esos patrones
#   Al final: resultados/<fecha>_secuencia/ con tabla resumen y mosaico de trayectorias.
#
# Pasos de cada corrida:
#   1. valida la opcion y los parametros (solo en los YAML que usa ESE patron)
#   2. carga ROS 2 Foxy y compila si el codigo cambio
#   3. copia la configuracion a resultados/<id>/ y aplica los cambios pedidos
#   4. lanza Gazebo + 5 robots + el patron (en su propia sesion de procesos)
#   5. ejecuta mision.py (START, registro, STOP, graficas); si Gazebo no arranca, reintenta 1 vez
#   6. cierra SOLO los procesos que abrio este script
#
# Codigos de salida: 0 ok | 2 argumento invalido | 3 otro Gazebo/lanzador abierto
#   4 corrida abortada | 5 opcion aun no implementada | 6 Gazebo no arranco | 130 Ctrl+C
# =============================================================================
set -u
set -o pipefail            # en "a | b" el error de a no se pierde detras de b

AQUI="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"   # .../proyecto
WS="$(dirname "$AQUI")"                                                # workspace
CONFIG_SRC="$WS/src/ros2swarm/config/burger"
N_ROBOTS=5
DUR=60
COMANDO="$0 $*"

# ------------------------- tabla de opciones -------------------------------
# numero | nombre | patron (launch) | nodo | subnodos | tipo | YAML que usa | parametros fijos | dur [s]
#   tipo: mov = movimiento, vot = votacion, comb = combinado (discute 20 s y luego se mueve)
#         form = algoritmo adicional 1 (formacion), comp = comparativa P vs PI
#         rodeo = algoritmo adicional 2 (rodeo), compr = comparativa rodeo con / sin consenso
#   parametros fijos: los impone la opcion (p. ej. la 11 es la 12 con ki = 0 -> control P)
B=movement_pattern/basic; V=voting_pattern/basic; C=movement_pattern/combined
F=movement_pattern/coordination/formacion_lider_pattern.yaml
RO=movement_pattern/coordination/rodeo_pattern.yaml
OPCIONES=(
  "1|Aggregation|aggregation_pattern|aggregation_pattern||mov|$B/aggregation_pattern.yaml"
  "2|Attraction|attraction_pattern|attraction_pattern||mov|$B/attraction_pattern.yaml"
  "3|Attraction 2|attraction_pattern2|attraction_pattern2||mov|$B/attraction_pattern2.yaml"
  "4|Dispersion|dispersion_pattern|dispersion_pattern||mov|$B/dispersion_pattern.yaml"
  "5|Drive|drive_pattern|drive_pattern||mov|$B/drive_pattern.yaml"
  "6|Minimalist Flocking|minimalist_flocking_pattern|minimalist_flocking_pattern||mov|$B/minimalist_flocking_pattern.yaml"
  "7|Random Walk|random_walk_pattern|random_walk||mov|$B/random_walk_pattern.yaml"
  "8|Discussed Dispersion|discussed_dispersion_pattern|discussed_dispersion_pattern|dispersion_pattern,majority_rule_pattern|comb|$C/discussed_dispersion_pattern.yaml"
  "9|Voter Model|voter_model_pattern|voter_model_pattern||vot|$V/voter_model_pattern.yaml"
  "10|Majority Rule|majority_rule_pattern|majority_rule_pattern||vot|$V/majority_rule_pattern.yaml"
  "11|Formacion con lider - control P|formacion_lider_pattern|formacion_lider_pattern||form|$F|formacion_ki=0.0|80"
  "12|Formacion con lider - control PI|formacion_lider_pattern|formacion_lider_pattern||form|$F||80"
  "13|Comparativa P vs PI (11 y luego 12)|-|-||comp|||"
  "14|Rodeo - control completo|rodeo_pattern|rodeo_pattern||rodeo|$RO||90"
  "15|Rodeo sin consenso angular (k_phi=0)|rodeo_pattern|rodeo_pattern||rodeo|$RO|rodeo_k_phi=0.0|90"
  "16|Comparativa rodeo (14 y luego 15)|-|-||compr|||"
)
# YAML comunes a todas las opciones (capas de proteccion y sensor)
YAML_COMUNES="hardware_protection_layer.yaml sensor_specification.yaml"

fallar() { echo "ERROR: $1" >&2; exit "${2:-1}"; }

mostrar_menu() {
  echo "=============== PROYECTO FINAL RAV — ROS2swarm (5 robots) ==============="
  for linea in "${OPCIONES[@]}"; do
    IFS='|' read -r num nombre _ _ _ tipo _ <<< "$linea"
    case $tipo in mov) t="movimiento";; vot) t="votacion";; comb) t="combinado";;
                  form) t="algoritmo 1";; rodeo) t="algoritmo 2";; comp|compr) t="comparativa";;
                  *) t="($tipo)";; esac
    printf " %2s) %-38s %s\n" "$num" "$nombre" "$t"
  done
  echo "  t) los 10 patrones seguidos  s) secuencia elegida (p. ej. 1-4 o 2,5,9)"
  echo "  r) ver ultimas corridas      c) compilar     q) salir"
  echo "  Ejemplos:  7    4 dur=90    5 drive_linear=0.1    1-4 dur=30"
}

# "todos" -> "1 2 ... 10";  "1-3,7" -> "1 2 3 7". Devuelve 1 si el texto no es una lista valida
expandir_lista() {
  [ "$1" = todos ] && { echo 1 2 3 4 5 6 7 8 9 10; return 0; }
  [[ "$1" =~ ^[0-9]+(-[0-9]+)?(,[0-9]+(-[0-9]+)?)*$ ]] || return 1
  local salida="" parte a b
  IFS=',' read -ra partes <<< "$1"
  for parte in "${partes[@]}"; do
    if [[ "$parte" == *-* ]]; then
      a=${parte%-*}; b=${parte#*-}
      [ "$a" -le "$b" ] || return 1
      salida+="$(seq "$a" "$b" | tr '\n' ' ')"
    else
      salida+="$parte "
    fi
  done
  echo $salida
}

# Ejecuta varios patrones seguidos. Cada uno es una corrida NORMAL de este mismo script
# (reinicia Gazebo), asi todos parten de las mismas condiciones iniciales.
correr_secuencia() {
  local lista="$1"; shift
  local dur_sec=30 kv
  DUR_EXPLICITA=0
  for kv in "$@"; do                               # en secuencia solo se acepta dur=
    case "$kv" in
      dur=*) dur_sec="${kv#dur=}"; DUR_EXPLICITA=1; [[ "$dur_sec" =~ ^[0-9]+([.][0-9]+)?$ ]] || fallar "dur debe ser un numero" 2 ;;
      *) fallar "en una secuencia solo se acepta dur= (para cambiar parametros, lanza el patron solo)" 2 ;;
    esac
  done
  local op
  for op in $lista; do                             # validar TODO antes de empezar
    buscar_opcion "$op" || fallar "opcion '$op' no existe (usa --lista)" 2
  done
  for op in $lista; do
    buscar_opcion "$op"
    case "$TIPO" in E2|E3) fallar "'$NOMBRE' estara disponible en el entregable $TIPO" 5 ;;
                    comp|compr) fallar "la opcion $op ya es una secuencia: lanzala sola" 2 ;; esac
  done
  if [ "${LANZAR_SOLO_VALIDAR:-0}" = 1 ]; then echo "SECUENCIA $lista dur=$dur_sec"; exit 0; fi

  local dir="$WS/resultados/$(date +%Y%m%d_%H%M%S)_secuencia"
  mkdir -p "$dir" || fallar "no se pudo crear $dir"
  echo "opcion carpeta codigo_salida" > "$dir/corridas.txt"
  local n=0 total rc d final=0
  total=$(echo $lista | wc -w)
  SEC_INTERRUMPIDA=0
  trap 'SEC_INTERRUMPIDA=1' INT TERM              # Ctrl+C entre patrones o mientras uno se cierra
  for op in $lista; do
    n=$((n+1)); buscar_opcion "$op"
    d="$dur_sec"; [ "$TIPO" = comb ] && d=$(python3 -c "import sys; print(float(sys.argv[1]) + 20)" "$dur_sec")
    [ -n "$DUR_OPCION" ] && [ "$DUR_EXPLICITA" = 0 ] && d="$DUR_OPCION"      # formacion: 80 s
    echo
    echo "################################################################"
    echo "#  SECUENCIA $n/$total  —  [$op] $NOMBRE  ($d s)"
    echo "################################################################"
    : > "$dir/.ultima"
    LANZAR_EN_SECUENCIA=1 LANZAR_ANOTAR="$dir/.ultima" bash "$AQUI/lanzar.sh" "$op" "dur=$d"
    rc=$?
    echo "$op $(cat "$dir/.ultima") $rc" >> "$dir/corridas.txt"
    [ $rc -ne 0 ] && [ $final -eq 0 ] && final=4      # algun patron no termino completo
    if [ $rc -eq 130 ] || [ $SEC_INTERRUMPIDA = 1 ]; then
      echo ">> Secuencia detenida con Ctrl+C en el patron $op."; final=130; break
    fi
    [ $rc -eq 3 ] && { echo ">> Secuencia detenida: otro Gazebo abierto."; final=3; break; }
  done
  rm -f "$dir/.ultima"
  case "${COMPARAR:-0}" in                        # 13 / 16: grafica y tabla comparativa
    formacion) python3 "$AQUI/comparar.py" "$dir" $(awk 'NR > 1 && NF == 3 {print $2}' "$dir/corridas.txt") \
                 || echo "AVISO: no se pudo generar la comparativa" ;;
    rodeo) python3 "$AQUI/comparar_rodeo.py" "$dir" $(awk 'NR > 1 && NF == 3 {print $2}' "$dir/corridas.txt") \
             || echo "AVISO: no se pudo generar la comparativa" ;;
  esac
  if python3 "$AQUI/generar_evidencias.py" --secuencia "$dir" > /dev/null; then
    echo ">> Secuencia terminada. Resumen: $dir/resumen_secuencia.md"
  else
    echo "AVISO: no se pudo generar el resumen de la secuencia (datos en $dir/corridas.txt)"
    [ $final -eq 0 ] && final=4
  fi
  exit $final                                      # 0 solo si TODOS los patrones terminaron completos
}

# Busca la opcion pedida y llena NOMBRE, PATRON, NODO, SUBNODOS, TIPO, YAML, FIJOS, DUR_OPCION
buscar_opcion() {
  for linea in "${OPCIONES[@]}"; do
    IFS='|' read -r num NOMBRE PATRON NODO SUBNODOS TIPO YAML FIJOS DUR_OPCION <<< "$linea"
    [ "$num" = "$1" ] && return 0
  done
  return 1
}

# Devuelve el YAML (relativo a config/burger) de ESTE patron que contiene la clave pedida
buscar_yaml() {
  for y in $YAML $YAML_COMUNES; do
    grep -qE "^[[:space:]]+$1:" "$CONFIG_SRC/$y" 2>/dev/null && { echo "$y"; return 0; }
  done
  return 1
}

cargar_ros() {
  set +u                                         # los setup.bash de ROS usan variables sin definir
  source /opt/ros/foxy/setup.bash || fallar "no se encontro ROS 2 Foxy en /opt/ros/foxy"
  [ -f "$HOME/colcon_ws/install/local_setup.bash" ] && source "$HOME/colcon_ws/install/local_setup.bash"
  [ -f "$WS/install/local_setup.bash" ] && source "$WS/install/local_setup.bash"
  set -u
  for pkg in gazebo_ros turtlebot3_gazebo; do
    ros2 pkg prefix "$pkg" >/dev/null 2>&1 || fallar "falta el paquete ROS $pkg"
  done
  python3 -c "import numpy, matplotlib, yaml" 2>/dev/null || fallar "faltan numpy/matplotlib/pyyaml"
  export ROS_DOMAIN_ID=42 TURTLEBOT3_MODEL=burger ACT8_HIDE_LIDAR=1
  export FASTRTPS_DEFAULT_PROFILES_FILE="$AQUI/fastdds_udp.xml"
  export GAZEBO_MODEL_PATH="/opt/ros/foxy/share/turtlebot3_gazebo/models${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}"
}

huella_src() {            # huella del CONTENIDO de src/ (detecta cambios, archivos nuevos y borrados)
  (cd "$WS" && find src -type f ! -path '*/__pycache__/*' -print0 | sort -z | xargs -0 md5sum | md5sum | cut -d' ' -f1)
}

compilar() {
  echo ">> Compilando workspace..."
  rm -f "$WS/install/.stamp"
  (cd "$WS" && colcon build --symlink-install \
     --packages-select communication_interfaces ros2swarm launch_gazebo 2>&1 | tail -3) \
     || fallar "fallo la compilacion (revisa $WS/log/latest_build)"
  huella_src > "$WS/install/.stamp"              # solo si compilo bien
  set +u; source "$WS/install/local_setup.bash"; set -u
}

compilar_si_cambio() {    # compila si no hay sello o si la huella de src/ cambio
  if [ ! -f "$WS/install/.stamp" ] || [ "$(cat "$WS/install/.stamp")" != "$(huella_src)" ]; then
    compilar
  fi
}

ver_resultados() {
  ls -1t "$WS/resultados" 2>/dev/null | head -10 | while read -r d; do
    printf "  %-32s %s\n" "$d" "$(python3 -c "import json;print(json.load(open('$WS/resultados/$d/resumen.json'))['estado'])" 2>/dev/null || echo '?')"
  done
}

# ------------------------- 1. leer argumentos ------------------------------
if [ "${1:-}" = "--lista" ]; then mostrar_menu; exit 0; fi

# Un solo lanzador a la vez (tambien protege la compilacion del menu).
# Las corridas de una secuencia son hijas del lanzador que ya tiene el candado.
if [ "${LANZAR_EN_SECUENCIA:-0}" != 1 ]; then
  exec 9>/tmp/lanzar_proyecto_final.lock
  flock -n 9 || fallar "ya hay otro lanzar.sh en ejecucion" 3
fi

if [ $# -eq 0 ]; then                            # sin argumentos: menu interactivo
  while true; do
    mostrar_menu
    read -r -p "Elige una opcion: " OP EXTRA
    case "$OP" in
      q) exit 0 ;;
      r) ver_resultados; continue ;;
      c) cargar_ros; compilar; continue ;;
      t) set -- todos ${EXTRA:-}; break ;;
      s) read -r -p "Lista de patrones (p. ej. 1-4 o 2,5,9) y opcional dur=: " L EXTRA
         set -- "$L" ${EXTRA:-}; break ;;
      *) set -- "$OP" ${EXTRA:-}; COMANDO="$0 $*"; break ;;
    esac
  done
fi

# Secuencia: "todos", "1-4", "2,5,9" (un numero solo es una corrida normal)
if [ "$1" = todos ] || [[ "$1" == *[-,]* ]]; then
  LISTA="$(expandir_lista "$1")" || fallar "lista '$1' invalida (ejemplos: todos, 1-4, 2,5,9)" 2
  shift; correr_secuencia "$LISTA" "$@"
fi

OP="$1"; shift
buscar_opcion "$OP" || fallar "opcion '$OP' no existe (usa --lista)" 2
case "$TIPO" in E2|E3) fallar "'$NOMBRE' estara disponible en el entregable $TIPO" 5 ;; esac
if [ "$TIPO" = comp ]; then                      # 13 = secuencia 11,12 + grafica comparativa
  COMPARAR=formacion correr_secuencia "11 12" "$@"
fi
if [ "$TIPO" = compr ]; then                     # 16 = secuencia 14,15 + grafica comparativa
  COMPARAR=rodeo correr_secuencia "14 15" "$@"
fi
[ -n "$DUR_OPCION" ] && DUR="$DUR_OPCION"        # duracion propia de la opcion (se puede cambiar con dur=)
# Parametros que IMPONE la opcion (p. ej. la 11 es control P: ki = 0). El usuario no puede contradecirlos.
for fijo in $FIJOS; do
  for kv in "$@"; do
    if [ "${kv%%=*}" = "${fijo%%=*}" ] && [ "$kv" != "$fijo" ]; then
      fallar "la opcion $OP ($NOMBRE) exige $fijo; no se puede cambiar a ${kv#*=} (usa otra opcion)" 2
    fi
  done
done
set -- "$@" $FIJOS                               # se aplican al FINAL: nada los sobreescribe

CAMBIOS=()                                      # trios: yaml clave valor
for kv in "$@"; do
  clave="${kv%%=*}"; valor="${kv#*=}"
  [ "$clave" != "$kv" ] || fallar "argumento '$kv' debe tener la forma clave=valor" 2
  if [ "$clave" = "dur" ]; then
    [[ "$valor" =~ ^[0-9]+([.][0-9]+)?$ ]] || fallar "dur debe ser un numero de segundos" 2
    DUR="$valor"; continue
  fi
  y="$(buscar_yaml "$clave")" || fallar "'$clave' no es parametro de $NOMBRE (YAML: $YAML)" 2
  CAMBIOS+=("$y" "$clave" "$valor")
done

# ------------------------- 2. un solo Gazebo -------------------------------
if pgrep -x gzserver >/dev/null || [ "${LANZAR_FINGIR_GZ:-0}" = 1 ]; then
  [ "${LANZAR_NO_INTERACTIVO:-0}" = 1 ] && fallar "ya hay un Gazebo abierto (cierralo antes)" 3
  read -r -p "Hay un Gazebo abierto que no inicio este script. ¿Cerrarlo? [s/N] " r
  [ "$r" = "s" ] || [ "$r" = "S" ] || fallar "cancelado: cierra Gazebo antes de lanzar" 3
  pkill -x gzserver; pkill -x gzclient; sleep 2
fi

if [ "${LANZAR_SOLO_VALIDAR:-0}" = 1 ]; then
  echo "VALIDO opcion=$OP patron=$PATRON nodo=$NODO dur=$DUR cambios=${CAMBIOS[*]:-ninguno}"; exit 0
fi

# ------------------------- 3. entorno, compilacion, configuracion ----------
cargar_ros
compilar_si_cambio
ID="$(date +%Y%m%d_%H%M%S)_op${OP}"
OUT="$WS/resultados/$ID"
[ -e "$OUT" ] && OUT="${OUT}_$$"                 # dos corridas en el mismo segundo
mkdir -p "$OUT" || fallar "no se pudo crear $OUT"
[ -n "${LANZAR_ANOTAR:-}" ] && echo "$OUT" > "$LANZAR_ANOTAR"     # la secuencia sabe donde quedo
cp -rL "$CONFIG_SRC" "$OUT/config_burger" || fallar "no se pudo copiar la configuracion"
: > "$OUT/cambios.txt"
i=0
while [ $i -lt ${#CAMBIOS[@]} ]; do               # aplicar clave=valor sobre la COPIA
  python3 "$AQUI/set_param.py" "$OUT/config_burger/${CAMBIOS[$i]}" "${CAMBIOS[$((i+1))]}" "${CAMBIOS[$((i+2))]}" \
    | tee -a "$OUT/cambios.txt" || fallar "valor invalido para ${CAMBIOS[$((i+1))]}" 2
  i=$((i+3))
done
export ACT8_CONFIG_DIR="$OUT/config_burger"      # create_enviroment lee la config desde aqui

LIDER=2
if [ "$TIPO" = form ]; then                      # validar la formacion ya con los cambios aplicados
  VALIDACION="$(python3 "$AQUI/validar_formacion.py" "$OUT/config_burger/$YAML" $N_ROBOTS)"; rv=$?
  echo "$VALIDACION" | tee "$OUT/validacion.txt" | grep -v '^LIDER='
  [ $rv -eq 0 ] || fallar "parametros de la formacion invalidos (detalle arriba); no se lanza nada" 2
  LIDER="$(echo "$VALIDACION" | sed -n 's/^LIDER=//p')"
fi
CENTRO=""
if [ "$TIPO" = rodeo ]; then                     # validar el rodeo ya con los cambios aplicados
  VALIDACION="$(python3 "$AQUI/validar_rodeo.py" "$OUT/config_burger/$YAML" $N_ROBOTS)"; rv=$?
  echo "$VALIDACION" | tee "$OUT/validacion.txt" | grep -v '^CENTRO='
  [ $rv -eq 0 ] || fallar "parametros del rodeo invalidos (detalle arriba); no se lanza nada" 2
  CENTRO="$(echo "$VALIDACION" | sed -n 's/^CENTRO=//p')"
fi

# ------------------------- 4. lanzar la simulacion -------------------------
SIM_PGID=""; MISION_PID=""; VISOR_PID=""; MARCA_PID=""
limpiar() {                                      # cierra SOLO lo que abrio este script
  [ -n "$VISOR_PID" ] && kill "$VISOR_PID" 2>/dev/null       # ayudante que abre la ventana
  [ -n "$MARCA_PID" ] && pkill -P "$MARCA_PID" 2>/dev/null; [ -n "$MARCA_PID" ] && kill "$MARCA_PID" 2>/dev/null
  pkill -f "tail -n 20 -f $OUT/opiniones.csv" 2>/dev/null   # ventana de opiniones
  [ -n "$SIM_PGID" ] || return 0
  echo ">> Cerrando simulacion (sesion $SIM_PGID)..."
  kill -INT -- "-$SIM_PGID" 2>/dev/null          # 1) Ctrl+C ordenado a ros2 launch
  # 2) gzserver/gzclient crean su propio GRUPO pero siguen en la misma SESION:
  #    se espera hasta 10 s a que salgan; si no, TERM y al final KILL a toda la sesion
  for k in $(seq 1 20); do
    pgrep -s "$SIM_PGID" >/dev/null || break
    [ "$k" = 8 ]  && pkill -TERM -s "$SIM_PGID" 2>/dev/null
    [ "$k" = 16 ] && pkill -KILL -s "$SIM_PGID" 2>/dev/null
    sleep 0.5
  done
  if pgrep -s "$SIM_PGID" >/dev/null; then
    echo "AVISO: quedaron procesos de la simulacion:"; pgrep -a -s "$SIM_PGID"; RESIDUOS=1
  else
    echo ">> Simulacion cerrada."
  fi
  SIM_PGID=""
}
RESIDUOS=0
trap limpiar EXIT
# Ctrl+C (o kill -INT a este script): se reenvia a mision.py, que detiene los robots en orden
INTERRUMPIDO=0
trap 'INTERRUMPIDO=1; [ -n "$MISION_PID" ] && kill -INT "$MISION_PID" 2>/dev/null' INT TERM

ALG=""; [ "$TIPO" = form ] && ALG="--algoritmo formacion --lider $LIDER"
[ "$TIPO" = rodeo ] && ALG="--algoritmo rodeo"
VOT=""; CANAL=""
case "$TIPO" in vot|comb) VOT="--votacion" ;; esac
case "$PATRON" in                              # topico donde opina ESTE patron
  voter_model_pattern) CANAL=/voting_broadcast ;;
  majority_rule_pattern|discussed_dispersion_pattern) CANAL=/majority_broadcast ;;
esac

# Lanza Gazebo + robots + patron y corre la mision en la carpeta $1. Devuelve el codigo de mision.py
correr_una_vez() {
  local dir="$1"
  echo ">> [$OP] $NOMBRE  |  $N_ROBOTS robots  |  ${DUR} s  |  resultados: $dir"
  # 9>&- : los hijos no heredan el candado de lanzar.sh
  setsid ros2 launch launch_gazebo create_enviroment.launch.py 9>&- \
    gazebo_world:=arena_large_act8.world pattern:="$PATRON" \
    number_robots:=$N_ROBOTS total_robots:=$N_ROBOTS robot:=burger sensor_type:=lidar \
    x_start:=0.0 x_dist:=0.0 y_start:=-3.0 y_dist:=1.5 \
    driving_swarm:=False logging:=False log_level:=info > "$dir/launch.log" 2>&1 &
  SIM_PGID=$!                                    # con setsid, este PID es el ID del grupo y de la sesion
  if [ -n "$CENTRO" ]; then                      # rodeo: marca VISUAL del objetivo (sin colision)
    ( timeout 90 ros2 run gazebo_ros spawn_entity.py -entity objetivo_rodeo -timeout 80 \
        -file "$AQUI/objetivo_rodeo.sdf" -x "${CENTRO%,*}" -y "${CENTRO#*,}" ) > "$dir/objetivo.log" 2>&1 9>&- &
    MARCA_PID=$!
  fi
  if [ -n "$VOT" ]; then                         # ventana con las opiniones en vivo
    ( sleep 8; gnome-terminal --geometry=60x14+1290+80 --title="Opiniones en vivo" -- \
        bash -c "timeout $(( ${DUR%.*} + 40 )) tail -n 20 -f $dir/opiniones.csv" ) >/dev/null 2>&1 9>&- &
    VISOR_PID=$!
  fi
  python3 "$AQUI/mision.py" --opcion "$OP" --nodo "$NODO" --subnodos "$SUBNODOS" --n $N_ROBOTS \
      --dur "$DUR" --out "$dir" --comando "$COMANDO" --canal "$CANAL" $VOT $ALG 9>&- \
      > >(tee -a "$dir/mision.log") 2>&1 &         # se ve en la terminal y queda guardado en mision.log
  MISION_PID=$!
  wait "$MISION_PID"; local rc=$?
  while kill -0 "$MISION_PID" 2>/dev/null; do    # 'wait' vuelve antes si llega Ctrl+C: esperar de nuevo
    wait "$MISION_PID"; rc=$?
  done
  MISION_PID=""
  return $rc
}

# ------------------------- 5. mision (con un reintento si Gazebo no arranca) ----
# Prueba del reintento (pruebas/): el primer intento declara "Gazebo no arranco" a los 0.5 s
[ "${LANZAR_PRUEBA_REINTENTO:-0}" = 1 ] && export MISION_RELOJ_MAX_S=0.5
correr_una_vez "$OUT"; RC=$?
unset MISION_RELOJ_MAX_S
if [ $RC -eq 6 ] && [ $INTERRUMPIDO = 0 ]; then
  echo ">> Gazebo fallo al arrancar (fallo intermitente de Gazebo 11 al crear robots). Reintentando..."
  limpiar
  mkdir -p "$OUT/intento1"                       # todo lo generado por el intento fallido
  for x in "$OUT"/*; do
    case "$(basename "$x")" in config_burger|cambios.txt|intento1) ;; *) mv "$x" "$OUT/intento1/" ;; esac
  done
  correr_una_vez "$OUT"; RC=$?
fi
grep -i -E "traceback|exception" "$OUT/launch.log" | grep -v -i ScanCalculationFunctions | head -5
limpiar
[ $RC -eq 0 ] && [ $RESIDUOS = 1 ] && RC=4      # quedaron procesos: no se reporta como exito
[ $INTERRUMPIDO = 1 ] && RC=130                  # Ctrl+C en cualquier momento (incluso limpiando)
exit $RC
