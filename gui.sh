#!/usr/bin/env bash
# Script para iniciar la Interfaz Gráfica del Gemelo Digital
cd "$(dirname "$0")"

if [ -f "./.venv/bin/python3" ]; then
    ./.venv/bin/python3 app_gui.py "$@"
else
    python3 app_gui.py "$@"
fi
