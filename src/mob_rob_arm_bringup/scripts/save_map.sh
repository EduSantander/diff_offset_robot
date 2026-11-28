#!/usr/bin/env bash
# Guarda el mapa que esta construyendo slam_toolbox (slam_mode:=mapping) en
#   src/mob_rob_arm_bringup/maps/<mundo>/<mundo>.{posegraph,data}  -> lo usa slam_mode:=localization
#   src/mob_rob_arm_bringup/maps/<mundo>/<mundo>.{pgm,yaml}        -> imagen del mapa (consulta/map_server)
# Si ya habia un mapa de ese mundo, se mueve a maps/<mundo>/backup_<fecha>/ (no se pierde).
#
# Uso (con la simulacion en modo mapping corriendo):
#   ./src/mob_rob_arm_bringup/scripts/save_map.sh            # mundo almacen
#   ./src/mob_rob_arm_bringup/scripts/save_map.sh room_with_pillars
set -euo pipefail

world="${1:-almacen}"
maps_dir="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)/maps"
dir="$maps_dir/$world"
base="$dir/$world"
mkdir -p "$dir"

if ls "$base".* >/dev/null 2>&1; then
  backup="$dir/backup_$(date +%Y%m%d_%H%M%S)"
  mkdir -p "$backup"
  mv "$base".* "$backup"/
  echo "Mapa anterior movido a $backup"
fi

echo "Guardando pose-graph en $base.posegraph/.data ..."
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$base'}"

echo "Guardando imagen en $base.pgm/.yaml ..."
ros2 run nav2_map_server map_saver_cli -f "$base" --ros-args -p use_sim_time:=true

ls -l "$base".*
echo "Listo. Para usarlo: ros2 launch mob_rob_arm_bringup robot_nav2.launch.py world:=$world"
