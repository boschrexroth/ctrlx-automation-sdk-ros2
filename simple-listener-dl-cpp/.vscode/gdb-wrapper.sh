#!/bin/bash
# 1. ROS-Workspace-Umgebung laden
source "${1}/install/setup.bash"

# 2. GDB mit allen übergebenen Argumenten starten
exec /usr/bin/gdb "$@"
