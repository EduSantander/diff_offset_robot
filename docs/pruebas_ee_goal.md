# Pruebas con `ee_goal`: mandar posiciones al efector

Guía rápida para mandar poses 6D (posición + orientación) al efector del UR10 y que el
controlador de cuerpo completo (jacobiano extendido J_ext) mueva base, columna y brazo.

## 1. Arrancar la simulación

```bash
cd ~/diff_offset_robot
source install/setup.bash
ros2 launch mob_rob_arm_bringup robot_nav2.launch.py
```

Espera unos 30 s, hasta que Gazebo y RViz estén listos. Si Gazebo se cierra al arrancar
(`exit code 255`), vuelve a lanzar el comando: es un fallo intermitente de Gazebo.

## 2. Mandar un objetivo

En **otra terminal**:

```bash
cd ~/diff_offset_robot
source install/setup.bash
ros2 run kinematics_controller ee_goal X Y Z ROLL PITCH YAW
```

| Argumento | Unidad | Significado |
|---|---|---|
| X, Y | m | Posición en el mapa (frame `map`; el robot aparece en 0, 0) |
| Z | m | Altura sobre el suelo |
| ROLL, PITCH, YAW | grados | Orientación de la herramienta (`ur10_tool0`) |

Orientaciones útiles:

| ROLL PITCH YAW | La herramienta apunta... |
|---|---|
| `180 0 0` | Hacia abajo |
| `0 90 0` | Hacia el frente (+x del mapa) |
| `0 90 90` | Hacia +y del mapa |

### Ejemplos (mundo `almacen`)

```bash
# Cerca del robot: solo se mueve el brazo
ros2 run kinematics_controller ee_goal 1.2 0.2 1.3 180 0 0

# Lejos: planifica ruta, pliega el brazo, viaja y se aproxima
ros2 run kinematics_controller ee_goal 4.0 1.5 1.2 180 0 0

# Dentro del pasillo de estanterías
ros2 run kinematics_controller ee_goal -3.6 1.45 1.0 180 0 0

# Cruzando la puerta hacia la sala suroeste
ros2 run kinematics_controller ee_goal -3.2 -4.6 1.1 180 0 0
```

Para hacer las pruebas seguidas: `./demo_ee_goals.sh` (5 objetivos con 10 s entre cada uno).

## 3. Qué muestra mientras trabaja

```
PLAN                            pide la ruta al planificador de Nav2
TRACK RECOGER | ...             pliega el brazo dentro de la huella
TRACK TRASLADO | ...            viaja por la ruta con el brazo plegado
TRACK APROXIMACION | ...        lleva el efector a la pose objetivo
HOLD | ... LLEGO: error 6 mm, 0.2 deg
```

Al llegar el robot queda en **HOLD**: sigue sujetando la pose. El comando termina solo.

Si el objetivo está a menos de 1 m (en planta) de la base del UR10, no hay ruta: solo hay
APROXIMACION.

## 4. Otros comandos

| Para... | Comando |
|---|---|
| Detener o soltar el robot | `ros2 run kinematics_controller ee_goal --cancel` |
| Fijar el efector donde está ahora | `ros2 run kinematics_controller ee_goal --here` |
| Ver el estado detallado | `ros2 topic echo /whole_body/status` |

En HOLD, mover el teleop o mandar un goal de Nav2 desde RViz también suelta el robot.
Mandar otro `ee_goal` reemplaza el objetivo anterior.

## 5. Límites y consejos

- **Alcance:** Z entre ~0.8 y ~2.2 m. La base del UR10 está a ~1.4 m del suelo y el brazo alcanza ~1.3 m.
- **Objetivos junto a obstáculos:** la torreta se coloca ~1.1 m antes del objetivo, mirando hacia él. Si esa
  zona está ocupada, el planificador puede fallar (`FALLO: no hay ruta...`): prueba un objetivo un poco más alejado del obstáculo.
- **El brazo no se comprueba contra obstáculos.** Solo la base (ruta de Nav2 y láser). Evita objetivos que obliguen al brazo a atravesar estanterías.
- **En RViz** puedes ver la referencia del efector añadiendo el tópico `/whole_body/ee_reference` (Pose).
- **Parámetros** (pesos, ganancias, velocidades, tolerancias): `src/mob_rob_arm_bringup/config/whole_body.yaml`.
  Para comparar, `mode: hybrid` usa Nav2 completo para la base y J_ext solo al final.
