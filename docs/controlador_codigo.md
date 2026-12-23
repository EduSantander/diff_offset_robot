# El controlador de cuerpo completo, explicado sobre el código

Este documento recorre, en el orden en que se ejecuta, el código que reparte el movimiento entre
los 10 motores del robot: jacobianos, tareas (ẋ₁, ẋ₂, u₀), pesos, pseudoinversa amortiguada,
prioridad de tareas y saturación. La teoría detrás de los pesos y de β está en
`docs/pesos_y_prioridad.md`.

Todo vive en dos archivos:

| Archivo | Contenido |
|---|---|
| `src/kinematics_controller/kinematics_controller/whole_body_controller.py` | Lazo de control y reparto entre motores |
| `src/kinematics_controller/kinematics_controller/mobile_manipulator_model.py` | Modelo: matriz M de la base y jacobianos |

Los números de línea (`archivo:línea`) corresponden a la versión actual del código.

## 0. Qué es cada vector y el orden de los 10 motores

| Nombre en el código | En las fórmulas | Tamaño | Qué es |
|---|---|---|---|
| `u` | u | 10 | Velocidades que se mandan a los motores: [α̇L, α̇R, φ̇, ḋ, q̇1 … q̇6] |
| `xdot` | ẋ₁ | 6 | Tarea 1: velocidad deseada del efector [vx, vy, vz, ωx, ωy, ωz] |
| `vb` | ẋ₂ | 3 | Tarea 2: velocidad deseada de la torreta [ẋP, ẏP, θ̇p] |
| `u0` | u₀ | 10 | Tarea 3: velocidad que acerca el brazo y la columna a su postura preferida |
| `J1` | J₁ = J_ext | 6×10 | Convierte u en velocidad del efector |
| `J2` | J₂ = [M \| 0] | 3×10 | Convierte u en velocidad de la torreta |
| `winv` / `Wi` | W⁻¹ | 10 / 10×10 | Inversa de los pesos (diagonal) |

**ẋ₁ y ẋ₂ no son posiciones: son las velocidades deseadas de cada tarea.** En el código se llaman
`xdot` y `vb`.

El orden de `u` importa en todo lo que sigue:

| Índices de `u` | Motores | Se publica en |
|---|---|---|
| 0, 1 | Ruedas izquierda y derecha | `/wheel_controller/commands` |
| 2 | Giro de la torreta φ | `/platform_controller/commands` |
| 3 | Columna prismática | `/arm_velocity_controller/commands` |
| 4 … 9 | Juntas q1 … q6 del UR10 | `/arm_velocity_controller/commands` |

La publicación está en `whole_body_controller.py:721-723`.

## 1. Los jacobianos (el modelo)

### 1a. La matriz M de la base (`mobile_manipulator_model.py:64`)

```
[x_P_dot, y_P_dot, theta_p_dot] = M(θc) @ [alphaL_dot, alphaR_dot, phi_dot]
```

Es el modelo de la base diferencial con el punto P descentrado:

- Las **dos primeras filas** dan la velocidad del punto P a partir de las ruedas. Dependen de θc, la
  orientación del chasis.
- La **tercera fila**, [−R/d2, R/d2, 1], dice que el giro de la torreta es el giro del chasis más φ̇.

### 1b. Jacobiano "virtual" J_v (`mobile_manipulator_model.py:102`)

Trata la base como si fueran **3 juntas ficticias** (x, y y giro en P) y construye cada columna con
la regla geométrica del jacobiano:

```python
J[0, 0] = 1 ; J[1, 1] = 1                  # x_P, y_P: prismaticas  [eje; 0]
J[:3, 2] = cross(z, p_E - P) ; J[5, 2] = 1 # giro en P  [z x (p_E - P); z]
J[:3, 3] = z_columna                       # columna: prismatica  [z; 0]
J[:3, 4 + i] = cross(z_i, p_E - o_i)       # UR10: rotacionales
J[3:, 4 + i] = z_i                         #   [z_i x (p_E - o_i); z_i]
```

- `p_E` es la posición del efector.
- `z_i` y `o_i` son el eje y el origen de cada junta. Salen de la cinemática directa (DH) con
  `fk_frames`.

### 1c. Jacobiano extendido J_ext (`mobile_manipulator_model.py:123`)

```python
G = np.eye(10); G[:3, :3] = build_M(p, theta_c)    # G = blockdiag(M, I7)
return jacobian_virtual(...) @ G                   # J_ext = J_v · G
```

Las juntas virtuales de la base no existen como motores, pero M las expresa en función de los
motores reales (ruedas y φ). Al multiplicar por G, el jacobiano queda **en función de los 10 motores
reales**: es la extensión del jacobiano del robot. Está verificado con `tools/check_jacobian.py`
contra sympy, diferencias finitas y KDL.

### 1d. J₂ (`whole_body_controller.py:774`)

```python
J2 = np.hstack([mm.build_M(self.p, th_c), np.zeros((3, 7))])   # 3x10
```

La velocidad de la torreta solo depende de las ruedas y de φ, a través de M. La columna y el brazo
no la afectan, por eso sus 7 columnas son ceros.

## 2. El lazo de control, step(), a 50 Hz (`whole_body_controller.py:658`)

### 2a. Estado y errores

- `read_state()` lee θc, x_P, y_P, θp (por TF) y d, q (por `/joint_states`).
- Con ellos, `T = mm.fk(...)` calcula la pose actual del efector.
- La referencia `r` (la trayectoria de RECOGER, TRASLADO y APROXIMACIÓN) da dónde **debería** estar
  el efector (`T_ref`, línea 679) y la torreta (`b_ref`) en el instante τ.

| Error | Tamaño | Qué mide |
|---|---|---|
| `e_p` | 3 | Error de posición del efector |
| `e_o` | 3 | Error de orientación de Siciliano, ½ Σ nᵢ × n_dᵢ (`whole_body_controller.py:134`). Apunta en el eje alrededor del cual hay que girar |
| `e_b` | 3 | Error de la torreta (x, y, ángulo) |

### 2b. Escalado de tiempo y prealimentación (líneas 686-705)

- `scale` (línea 687) vale 1 si el error es menor de 8 cm, baja linealmente y llega a 0 a los
  25 cm, o si el láser detecta un obstáculo.
- El tiempo de la referencia avanza `τ += dt · scale`. Si el robot se atrasa, la referencia lo espera.
- **Prealimentación** (desde la línea 699): derivada numérica de la referencia, comparando τ con
  τ + 0.02 s. Las tres velocidades van multiplicadas por `scale`:

| Variable | Qué es |
|---|---|
| `v_ff` | Velocidad lineal deseada del efector |
| `w_ff` | Velocidad angular deseada del efector (con el logaritmo de la rotación) |
| `vb_ff` | Velocidad deseada de la torreta |

### 2c. Las tres tareas (líneas 709-715)

```python
xdot = np.r_[v_ff + kp_pos * e_p, w_ff + kp_ori * e_o]             # x1 (6)
vb   = vb_ff + kp_base * e_b                                       # x2 (3)
u0   = np.r_[0, 0, 0, k_null * (d_pref - d), k_null * (q_pref - q)]  # u0 (10)
```

- **ẋ₁ y ẋ₂** siguen la misma estructura: **prealimentación + ganancia × error**, una ley
  cinemática proporcional, sin PID. La prealimentación hace que siga la trayectoria y el término
  proporcional corrige lo que se desvía (kp = 2.0).
- **u₀** empuja cada junta hacia su postura preferida. Sus 3 primeras componentes son 0 porque la
  base no tiene "postura".
- La postura preferida también depende de β: `q_pref = β·q_stow + (1 − β)·q_preferida`. Con β = 1
  (traslado) el brazo tiende a estar plegado; con β = 0 (aproximación), a la postura cómoda.

### 2d. Los pesos (líneas 717-719)

```python
w = wa ** (1 - beta) * wb ** beta                  # 3 valores: [base, columna, brazo]
winv = np.r_[[1 / w[0]] * 3, 1 / w[1], [1 / w[2]] * 6]   # 10 valores, uno por motor
```

- `wa = (20, 1, 1)` es el reparto "trabaja el brazo" y `wb = (1, 10, 10)`, el reparto "trabaja la
  base". Se leen de `whole_body.yaml` (`whole_body_controller.py:258-260`).
- Se calculan solo 3 pesos y luego se **expanden a 10**: el peso de base para las dos ruedas y la
  torreta, el de columna para la columna y el de brazo para las 6 juntas.
- Se guarda directamente **la inversa**, W⁻¹, porque es lo que usa la fórmula. Como W es diagonal,
  invertirla es dividir cada elemento.

## 3. La pseudoinversa ponderada y amortiguada, pinv() (`whole_body_controller.py:760`)

```python
A = J @ Wi @ J.T + (self.damping ** 2) * np.eye(J.shape[0])   # J W^-1 J^T + lambda^2 I
return Wi @ J.T @ np.linalg.inv(A)                            # W^-1 J^T (...)^-1
```

Es exactamente J_W⁺ = W⁻¹Jᵀ(JW⁻¹Jᵀ + λ²I)⁻¹, con λ = `damping` = 0.02:

- `Wi` hace la **ponderación**: los motores con peso alto, y por tanto `Wi` pequeño, reciben menos
  movimiento.
- `λ²I` hace el **amortiguamiento**. Lejos de singularidades es despreciable; cerca, evita que la
  matriz invertida tenga valores casi nulos y que `u` se dispare.
- Es una sola función que sirve para cualquier J, y `solve()` la usa tres veces.

## 4. La asignación de tareas, solve() (`whole_body_controller.py:765`)

```python
Wi  = np.diag(winv * free)               # W^-1; free apaga la columna en su tope
J1p = self.pinv(J1, Wi)                  # J1^+ (10x6)
u   = J1p @ xdot                         # (1) tarea 1: J1^+ x1
N1  = I - J1p @ J1                       # espacio nulo de la tarea 1 (10x10)
J2N = J2 @ N1                            # J2 N1 (3x10)
u   = u + self.pinv(J2N, Wi) @ (vb - J2 @ u)
                                         # (2) tarea 2: (J2 N1)^+ (x2 - J2 J1^+ x1)
Ja  = np.vstack([J1, J2])                # tareas 1+2 apiladas (9x10)
u   = u + (I - self.pinv(Ja, Wi) @ Ja) @ (u0 * free)
                                         # (3) tarea 3: N12 u0
```

Paso a paso:

1. **`u = J1p @ xdot`.** Es la mejor solución para mover el efector como quiere la tarea 1, con el
   reparto que dictan los pesos. Hasta aquí, la torreta se mueve "por accidente" lo que haga falta
   para el efector.
2. **`N1 = I − J1p @ J1`.** Es el **proyector al espacio nulo**: transforma cualquier vector de
   motores en otro que **no mueve el efector**. Con 10 motores y 6 direcciones del efector quedan 4
   grados de libertad libres.
3. **`vb - J2 @ u`.** `J2 @ u` es lo que la tarea 1 ya movió la torreta. Restándolo de lo deseado
   (`vb`) queda **solo lo que falta**; no se pide dos veces.
4. **`self.pinv(J2N, Wi) @ (...)`.** Corrige la torreta usando solo movimientos de la forma
   N₁·(algo), así que **no estropea el efector**. Antes de esta formulación, la torreta llegaba con
   35° de error; ahora llega con menos de 6°.
5. **`I − pinv(Ja) @ Ja`.** Es el proyector al espacio nulo de **las dos tareas juntas** (N₁₂). La
   postura `u0` solo usa lo que sobra después del efector y de la torreta: en la práctica, 1 grado
   de libertad libre (10 − 6 − 3).

Las tres llamadas usan la **misma `Wi`**, así que los pesos influyen en las tres tareas.

| Matriz | Tamaño |
|---|---|
| `J1p` = J₁⁺ | 10×6 |
| `N1` | 10×10 |
| `J2N` = J₂N₁ | 3×10 |
| `pinv(J2N)` | 10×3 |
| `Ja` | 9×10 |

### Topes de la columna (líneas 779-794)

- Si la columna está en su tope y la solución la empuja hacia fuera, `free[3] = False` y **se
  repite el cálculo** con el peso de la columna anulado (`Wi` en 0), como si no existiera.
- Se hacen como mucho 3 pasadas.
- Este corte brusco es el que detectó el banco de pruebas: la velocidad de la columna cae de golpe
  a 0 y provoca saltos.

### Saturación (líneas 795-796)

```python
s = np.max(np.abs(u) / lim)
return u / s if s > 1.0 else u
```

- Si algún motor supera su límite (ruedas 1.5 rad/s, φ 0.5 rad/s, columna 0.08 m/s, juntas
  0.6 rad/s), se **divide todo el vector** por el mismo factor.
- Así se mantiene la **dirección** del movimiento: el efector va más lento, pero no se tuerce.
  Recortar cada motor por separado sí cambiaría la dirección.

### Extra: manipulabilidad (líneas 775-776)

`|det(J1[:, 4:])|` usa las 6 columnas del UR10. Mide lo lejos que está el brazo de una singularidad
(0 = singular). No interviene en el control: solo se publica para el banco de pruebas (`manip_min`).

## 5. Detalles finos

- **El amortiguamiento hace que N₁ no sea un proyector exacto.** Con λ > 0, `J1p @ J1` no es
  exactamente una proyección, así que la tarea 2 puede afectar un poquito a la 1. Con λ = 0.02 el
  efecto es despreciable; es el compromiso habitual del método de mínimos cuadrados amortiguados.
- **N₁₂ se calcula apilando J₁ y J₂.** Es la forma estándar y equivale a pedir que u₀ no afecte a
  ninguna de las dos tareas.
- **`scale` frena solo la prealimentación,** no los términos de corrección. Cuando el robot se
  atrasa, la referencia espera pero el controlador sigue corrigiendo el error.

## 6. Resumen en una tabla

| Paso | Código | Fórmula |
|---|---|---|
| Modelo de la base | `build_M` | [ẋP, ẏP, θ̇p] = M(θc)·[α̇L, α̇R, φ̇] |
| Jacobiano extendido | `jacobian_ext` | J_ext = J_v · blockdiag(M, I₇) |
| Tarea 1 | `xdot` | ẋ₁ = v_ff + kp·e (6) |
| Tarea 2 | `vb` | ẋ₂ = vb_ff + kp_base·e_b (3) |
| Tarea 3 | `u0` | u₀ = k_null·(q_pref − q) (10) |
| Pesos | `w`, `winv` | w = w_a^(1−β)·w_b^β, W⁻¹ diagonal |
| Pseudoinversa | `pinv` | J⁺ = W⁻¹Jᵀ(JW⁻¹Jᵀ + λ²I)⁻¹ |
| Prioridad | `solve` | u = J₁⁺ẋ₁ + (J₂N₁)⁺(ẋ₂ − J₂J₁⁺ẋ₁) + N₁₂u₀ |
| Límites | `solve` | Columna apagada en su tope; u escalado si algún motor se pasa |
