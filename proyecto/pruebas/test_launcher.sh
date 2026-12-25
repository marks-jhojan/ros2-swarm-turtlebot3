#!/bin/bash
# =============================================================================
# test_launcher.sh — Pruebas de lanzar.sh SIN abrir Gazebo.
# Usa LANZAR_SOLO_VALIDAR=1: el launcher valida argumentos y sale antes de lanzar.
# Uso: bash pruebas/test_launcher.sh   (desde proyecto/)
# =============================================================================
L="$(cd "$(dirname "$0")/.." && pwd)/lanzar.sh"
FALLOS=0

esperar_codigo() {   # esperar_codigo <codigo_esperado> <descripcion> <args...>
  local esperado=$1 desc=$2; shift 2
  LANZAR_SOLO_VALIDAR=1 LANZAR_NO_INTERACTIVO=1 bash "$L" "$@" >/dev/null 2>&1
  local real=$?
  if [ "$real" = "$esperado" ]; then echo "OK    $desc"; else echo "FALLA $desc (esperado $esperado, real $real)"; FALLOS=$((FALLOS+1)); fi
}

# --lista imprime las 16 opciones
N=$(bash "$L" --lista 2>/dev/null | grep -c -E '^ *[0-9]+\) ')
[ "$N" = 16 ] && echo "OK    --lista muestra 16 opciones" || { echo "FALLA --lista muestra $N opciones"; FALLOS=$((FALLOS+1)); }

esperar_codigo 0 "opcion 1 valida"            1
esperar_codigo 0 "opcion 10 con dur=30"       10 dur=30
esperar_codigo 2 "opcion 0 invalida"          0
esperar_codigo 2 "opcion 17 invalida"         17
esperar_codigo 2 "opcion abc invalida"        abc
esperar_codigo 2 "dur no numerica"            5 dur=abc
esperar_codigo 2 "parametro inexistente"      5 parametro_que_no_existe=1
esperar_codigo 0 "parametro valido del YAML"  5 drive_linear=0.1
esperar_codigo 0 "opcion 11 (formacion P)"    11
esperar_codigo 0 "opcion 14 (rodeo)"          14
esperar_codigo 0 "opcion 14 con rodeo_k_r"    14 rodeo_k_r=0.3
esperar_codigo 0 "opcion 16 (comparativa rodeo)" 16
esperar_codigo 2 "15 con k_phi contradictorio" 15 rodeo_k_phi=0.4
esperar_codigo 2 "parametro de formacion en rodeo" 14 formacion_kp=0.8
esperar_codigo 0 "opcion 12 con formacion_kp" 12 formacion_kp=0.8
esperar_codigo 0 "opcion 13 (comparativa)"    13
esperar_codigo 2 "parametro de OTRO patron"   5 attraction_max_range=2.0
esperar_codigo 0 "parametro de la capa comun" 5 max_translational_velocity=0.2

# En la opcion 8 (combinado) el parametro debe ir al YAML del combinado, no al de Majority Rule suelto
SAL=$(LANZAR_SOLO_VALIDAR=1 LANZAR_NO_INTERACTIVO=1 bash "$L" 8 majority_rule_timer_period=3 2>&1)
echo "$SAL" | grep -q "combined/discussed_dispersion_pattern.yaml majority_rule_timer_period" \
  && echo "OK    opcion 8 usa el YAML del combinado" || { echo "FALLA opcion 8 YAML: $SAL"; FALLOS=$((FALLOS+1)); }
LANZAR_FINGIR_GZ=1 esperar_codigo 3 "gzserver ajeno sin permiso" 1

# Secuencias
esperar_codigo 0 "secuencia todos"                 todos
esperar_codigo 0 "secuencia 1-4 dur=30"            1-4 dur=30
esperar_codigo 0 "secuencia 2,5,9"                 2,5,9
esperar_codigo 2 "secuencia 1-20 (no existe 17)"   1-20
esperar_codigo 2 "secuencia 4-1 (rango al reves)"  4-1
esperar_codigo 2 "secuencia con parametro"         1-3 drive_linear=0.1
esperar_codigo 0 "secuencia con el rodeo"          10,14
esperar_codigo 2 "16 dentro de una secuencia"      14,16
esperar_codigo 2 "13 dentro de una secuencia"      12,13
esperar_codigo 0 "secuencia con dur=08 (cero a la izquierda)" 7-8 dur=08
SAL=$(LANZAR_SOLO_VALIDAR=1 bash "$L" 1-3,7 2>&1)
[ "$SAL" = "SECUENCIA 1 2 3 7 dur=30" ] && echo "OK    1-3,7 se expande a 1 2 3 7" \
  || { echo "FALLA expansion: $SAL"; FALLOS=$((FALLOS+1)); }

# La opcion 11 impone ki = 0 (control P) en el YAML de la formacion
SAL=$(LANZAR_SOLO_VALIDAR=1 bash "$L" 11 2>&1)
echo "$SAL" | grep -q "formacion_lider_pattern.yaml formacion_ki 0.0" && echo "OK    opcion 11 fija ki = 0" \
  || { echo "FALLA opcion 11 ki: $SAL"; FALLOS=$((FALLOS+1)); }
echo "$SAL" | grep -q "dur=80" && echo "OK    formacion dura 80 s por defecto" \
  || { echo "FALLA dur formacion: $SAL"; FALLOS=$((FALLOS+1)); }

esperar_codigo 2 "opcion 11 con ki contradictorio"  11 formacion_ki=0.1
esperar_codigo 0 "opcion 11 con ki=0.0 explicito"   11 formacion_ki=0.0

# La opcion 15 impone k_phi = 0 (sin consenso angular)
SAL=$(LANZAR_SOLO_VALIDAR=1 bash "$L" 15 2>&1)
echo "$SAL" | grep -q "rodeo_pattern.yaml rodeo_k_phi 0.0" && echo "OK    opcion 15 fija k_phi = 0" \
  || { echo "FALLA opcion 15 k_phi: $SAL"; FALLOS=$((FALLOS+1)); }
echo "$SAL" | grep -q "dur=90" && echo "OK    rodeo dura 90 s por defecto" \
  || { echo "FALLA dur rodeo: $SAL"; FALLOS=$((FALLOS+1)); }

echo "----"; [ $FALLOS = 0 ] && echo "TODAS LAS PRUEBAS PASAN" || echo "$FALLOS PRUEBA(S) FALLAN"
exit $FALLOS
