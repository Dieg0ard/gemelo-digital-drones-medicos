#!/usr/bin/env bash
# Script de inicio rápido del Gemelo Digital Cinemático
cd "$(dirname "$0")"

if [ -f "./.venv/bin/python3" ]; then
    ./.venv/bin/python3 main.py "$@"
else
    python3 main.py "$@"
fi
