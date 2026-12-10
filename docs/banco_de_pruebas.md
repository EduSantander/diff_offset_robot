# Banco de pruebas estándar

Sirve para medir el control de cuerpo completo **siempre de la misma forma** y comparar los
resultados entre etapas del proyecto: antes y después de una mejora, `whole_body` frente a
`hybrid`, o pesos distintos.

## 1. Las tres reglas que lo hacen comparable

1. **Mismos objetivos.** La suite está en `src/kinematics_controller/config/benchmark/almacen_v1.yaml`.
   **No se modifica una suite ya usada.** Si quieres cambiar o añadir objetivos, crea
   `almacen_v2.yaml`; los resultados de versiones distintas no se mezclan.
2. **Mismo inicio.** Antes de cada prueba el robot vuelve a "casa": la torreta a (0, 0, 0°), el
   brazo a su postura preferida y la columna a media carrera. Lo hace la orden `/whole_body/home`
   del controlador, y ese regreso no se mide.
3. **Trazabilidad.** Cada ejecución guarda el commit de git, los parámetros **reales** del controlador
   (leídos del nodo, no del yaml), el modo y la fecha. Si había cambios sin commitear, lo avisa y
   los marca con `*` en las comparaciones. Lo ideal es **hacer commit antes de correr el banco**.

## 2. Correrlo

Con la simulación lanzada y desde la carpeta del workspace:

```bash
cd ~/diff_offset_robot
source install/setup.bash
ros2 run kinematics_controller benchmark --label <etiqueta>
```

| Opción | Para qué |
|---|---|
| `--label baseline` | Nombre de la ejecución (obligatorio). Usa algo que diga qué cambiaste |
| `--mode hybrid` | Cambia el modo del controlador antes de empezar |
| `--reps 1` | Menos repeticiones, para una prueba rápida (la suite usa 3) |
| `--only cerca_abajo,pilares` | Solo algunos objetivos |

La suite completa (9 objetivos × 3 repeticiones) tarda unos 45–60 minutos. Con Ctrl-C se detiene
y se guarda lo que ya terminó.

## 3. Resultados

Se guardan en `benchmark_results/<fecha>_<etiqueta>/`:

| Archivo | Contenido | ¿En git? |
|---|---|---|
| `meta.yaml` | Commit, parámetros, suite, modo, comando usado | Sí |
| `summary.csv` | Una fila por prueba con todas las métricas | Sí |
| `summary_by_goal.csv` | Media y desviación por objetivo | Sí |
| `trials/*_debug.csv` | Serie temporal del controlador (50 Hz) | No (pesa) |
| `trials/*_pose.csv` | Pose real por TF (10 Hz) | No |
| `plots/` | Gráficas | No (se regeneran) |

Para generar las gráficas y comparar ejecuciones:

```bash
python3 src/kinematics_controller/tools/plot_benchmark.py benchmark_results/<ejecucion>
```

```bash
python3 src/kinematics_controller/tools/compare_benchmark.py benchmark_results/<A> benchmark_results/<B>
```

- `plot_benchmark.py` genera `plots/resumen.png` y una figura por prueba: recorrido en planta,
  errores, β y esfuerzo de cada grupo de motores. El fondo de color indica la fase.
- `compare_benchmark.py` imprime tablas por métrica y las guarda, junto con una gráfica, en
  `benchmark_results/comparaciones/`.

## 4. Métricas (`summary.csv`)

| Grupo | Columnas | Significado |
|---|---|---|
| Resultado | `success`, `result` | Si llegó dentro de la tolerancia (10 mm, 1°) o el motivo del fallo |
| Tiempos | `t_total_s`, `t_pre_track_s`, `t_recoger_s`, `t_traslado_s`, `t_aprox_s` | Total y por fase. `t_pre_track` es lo que tarda el planificador (en `hybrid`, la navegación de Nav2) |
| Precisión final | `err_pos_mm`, `err_ori_deg` | Medido por **TF** (`map → ur10_tool0`), no con el modelo, y promediado 1 s después de llegar |
| Seguimiento | `ee_track_rms_mm`, `ee_track_max_mm`, `ee_ori_track_max_deg` | Efector frente a su referencia mientras se mueve |
| | `base_track_rms_mm`, `base_track_max_mm`, `base_yaw_track_max_deg` | Torreta frente a la ruta de Nav2 (en el traslado) |
| Recorrido | `path_planned_m`, `path_driven_m` | Ruta planificada y distancia real de la torreta |
| Reparto | `effort_*`, `share_*_pct` | Esfuerzo de base, columna y brazo: ∫ Σ \|u\|/límite dt, con los comandos que de verdad recibieron los motores |
| | `share_base_traslado_pct`, `share_base_aprox_pct` | Porcentaje que pone la base en cada fase (muestra el efecto de los pesos y de β) |
| Calidad | `sat_pct`, `slow_pct`, `pause_s`, `replans` | Tiempo saturado, tiempo con la referencia frenada, pausas por obstáculo y replanificaciones |
| | `scan_min_m`, `manip_min` | Distancia mínima del láser y manipulabilidad mínima del UR10 (\|det J\|) |
| | `joint_margin_min_deg`, `column_margin_min_mm` | Distancia mínima a los límites (negativo = se pasó del tope) |
| Inicio | `start_*` | Pose real de partida, para comprobar que "casa" fue la misma |

En modo `hybrid` el tramo de Nav2 no pasa por el controlador. Por eso las métricas de seguimiento
solo cubren la parte final con J_ext; el tiempo, la precisión y el esfuerzo sí son comparables.

## 5. Flujo de trabajo recomendado

1. Haz el cambio (código o parámetros) y **haz commit**.
2. Corre el banco de pruebas con una etiqueta descriptiva, por ejemplo `--label suavizado_ruta`.
3. Compáralo con la referencia (`baseline_whole_body`) usando `compare_benchmark.py`.
4. Haz commit de `meta.yaml` y de los `summary*.csv` de la ejecución: así queda el histórico.

## 6. Limitaciones

- La pose del robot sale de la localización de SLAM, no de la verdad del simulador.
- El ángulo del chasis al inicio no se controla (la base diferencial no lo permite sin moverse);
  queda registrado en `start_th_c_deg`.
- Gazebo no es perfectamente repetible: por eso hay 3 repeticiones y se reporta la desviación.
