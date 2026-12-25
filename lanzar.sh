#!/bin/bash
# Atajo: ejecuta proyecto/lanzar.sh desde la raiz del repositorio
exec bash "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/proyecto/lanzar.sh" "$@"
