#!/usr/bin/env python3
"""Cambia un parametro de un YAML de ROS 2 conservando su tipo.

Uso: set_param.py archivo clave valor
  - bool / int / float / texto: se convierte al tipo que ya tenia el parametro.
  - listas: el valor se escribe como lista YAML, p. ej. "[-1.4, -1.4, -0.7, ...]", y debe
    seguir siendo una lista de la misma longitud (si no, error y no se toca el archivo).
Solo se usa sobre la COPIA de la configuracion que lanzar.sh guarda en cada corrida.
"""
import sys
import yaml

ruta, clave, crudo = sys.argv[1], sys.argv[2], sys.argv[3]
with open(ruta) as f:
    datos = yaml.safe_load(f)
params = datos['/**']['ros__parameters']
if clave not in params:
    raise SystemExit('Clave %s no existe en %s' % (clave, ruta))
viejo = params[clave]
try:
    if isinstance(viejo, bool):
        nuevo = crudo.lower() in ('1', 'true', 'yes')
    elif isinstance(viejo, int):
        nuevo = int(crudo)
    elif isinstance(viejo, float):
        nuevo = float(crudo)
    elif isinstance(viejo, list):
        nuevo = yaml.safe_load(crudo)
        if not isinstance(nuevo, list) or len(nuevo) != len(viejo):
            raise ValueError('debe ser una lista de %d elementos' % len(viejo))
        nuevo = [float(x) if isinstance(viejo[0], float) else x for x in nuevo]
    else:
        nuevo = crudo
except ValueError as e:
    raise SystemExit('Valor invalido para %s: %r (%s)' % (clave, crudo, e))
params[clave] = nuevo
with open(ruta, 'w') as f:
    yaml.safe_dump(datos, f, default_flow_style=None, sort_keys=False)
print('%s: %s %r -> %r' % (ruta.split('/')[-1], clave, viejo, nuevo))
