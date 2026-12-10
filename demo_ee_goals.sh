#!/usr/bin/env bash
# Demo del control de cuerpo completo con J_ext (modo whole_body):
# Nav2 solo planifica la ruta; base, columna y brazo los mueve el controlador con el jacobiano
# extendido. Manda 5 objetivos al efector, uno tras otro, con 10 s de espera entre pruebas.
# Requiere la simulacion ya lanzada:  ros2 launch mob_rob_arm_bringup robot_nav2.launch.py
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash
source install/setup.bash

run() {
  echo
  echo "=================================================================="
  echo " PRUEBA $1: $2"
  echo " Objetivo: X=$3 Y=$4 Z=$5  ROLL=$6 PITCH=$7 YAW=$8"
  echo "=================================================================="
  # ee_goal termina cuando el robot llega (queda en HOLD sujetando la pose) o falla
  ros2 run kinematics_controller ee_goal "$3" "$4" "$5" "$6" "$7" "$8"
  echo ">> Prueba $1 terminada (el robot mantiene la pose)."
}

pausa() {
  echo
  echo ">> Esperando 10 s antes de la siguiente prueba..."
  sleep 10
}

run 1 "Cerca: solo aproximacion, herramienta hacia abajo"          1.2  0.2  1.3  180 0  0
pausa
run 2 "Cerca: solo aproximacion, herramienta hacia el frente"      1.0 -0.3  1.6  0   90 0
pausa
run 3 "Lejos: recoger + traslado por la ruta de Nav2 + aproximacion (pilares)"  4.0  1.5  1.2  180 0  0
pausa
run 4 "Lejos: dentro del pasillo de estanterias"                    -3.6 1.45 1.0  180 0  0
pausa
run 5 "Lejos: cruzando la puerta hacia la sala suroeste"            -3.2 -4.6 1.1  180 0  0

echo
echo ">> Demo terminada. El robot sigue sujetando la ultima pose."
echo ">> Para soltarlo: usa el teleop o ejecuta"
echo "   ros2 run kinematics_controller ee_goal --cancel"
