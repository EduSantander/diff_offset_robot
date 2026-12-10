# Reparto del movimiento entre base y brazo: pesos, β y prioridad de tareas

Este documento explica cómo `whole_body_controller.py` decide **qué motor se mueve más**
para llevar el efector a la pose pedida. También separa qué partes vienen de la teoría
clásica de robótica y qué partes son decisiones de diseño de este proyecto.

## 1. El problema: más motores que direcciones

El efector tiene 6 velocidades (3 lineales y 3 angulares). El robot tiene 10 motores:

| Índice | Motor | Peso que le toca |
|---|---|---|
| u₁, u₂ | Ruedas izquierda y derecha (rad/s) | w_base |
| u₃ | Giro de la torreta φ̇ (rad/s) | w_base |
| u₄ | Columna prismática ḋ (m/s) | w_columna |
| u₅ … u₁₀ | Juntas del UR10 q̇₁ … q̇₆ (rad/s) | w_brazo |

La ecuación J_ext·u = ẋ tiene 6 ecuaciones y 10 incógnitas, así que tiene **infinitas soluciones**.
El robot puede llegar moviendo mucho la base y poco el brazo, o al revés. Hay que elegir una.

## 2. La pseudoinversa ponderada (teoría clásica)

De todas las soluciones se escoge la que tiene **menor "coste"**:

$$\min_u \ \tfrac12\, u^T W u \quad \text{sujeto a} \quad J u = \dot x,
\qquad W = \mathrm{diag}(w_1,\dots,w_{10})$$

Cada motor "cuesta" wᵢ·uᵢ². Se resuelve con multiplicadores de Lagrange:

1. Derivando el lagrangiano: W·u = Jᵀλ, es decir, u = W⁻¹Jᵀλ.
2. Sustituyendo en J·u = ẋ: J·W⁻¹·Jᵀ·λ = ẋ, es decir, λ = (J·W⁻¹·Jᵀ)⁻¹·ẋ.
3. Resultado:

$$u = \underbrace{W^{-1}J^T\,(J W^{-1} J^T)^{-1}}_{J_W^{+}}\ \dot x$$

**Regla práctica: peso alto = ese motor es "caro" = se mueve menos.**

Los pesos también compensan que las unidades son distintas. Un rad/s de rueda no equivale a un
rad/s de una junta del UR10, ni a un m/s de la columna.

**Amortiguamiento.** Cerca de una singularidad (por ejemplo, el brazo estirado), J·W⁻¹·Jᵀ casi
no se puede invertir y las velocidades se disparan. Por eso se suma λ²·I (en el código,
`damping = 0.02`):

$$J_W^{+} = W^{-1}J^T\,(J W^{-1} J^T + \lambda^2 I)^{-1}$$

Así se acepta un error pequeño a cambio de no pedir velocidades enormes
(*damped least squares*).

En el código:

```python
def pinv(self, J, Wi):
    A = J @ Wi @ J.T + (self.damping ** 2) * np.eye(J.shape[0])
    return Wi @ J.T @ np.linalg.inv(A)
```

### Ejemplo numérico de juguete

Supón una sola dirección que pueden producir dos motores por igual: ẋ = u_base + u_brazo.
La solución de mínimo coste es

$$u_i = \frac{1/w_i}{1/w_{base} + 1/w_{brazo}}\ \dot x$$

Cada motor aporta **en proporción a 1/peso**:

| w_base | w_brazo | Aporta la base | Aporta el brazo |
|---|---|---|---|
| 20 | 1 | 4.8 % | 95.2 % |
| 1 | 1 | 50 % | 50 % |
| 1 | 10 | 90.9 % | 9.1 % |

## 3. Prioridad de tareas (teoría clásica)

El controlador no resuelve una sola tarea, sino tres, ordenadas por importancia:

$$u = J_1^{+}\dot x_1 \;+\; (J_2 N_1)^{+}\big(\dot x_2 - J_2 J_1^{+}\dot x_1\big) \;+\; N_{12}\,u_0$$

| Término | Tarea | Qué hace |
|---|---|---|
| J₁⁺·ẋ₁ | 1. Efector (J₁ = J_ext) | Lleva el efector por su referencia 6D |
| N₁ = I − J₁⁺J₁ | (proyector) | Movimientos de los motores que **no mueven el efector**. Con 10 motores y 6 direcciones quedan 4 libres |
| (J₂N₁)⁺(ẋ₂ − J₂J₁⁺ẋ₁) | 2. Torreta sobre la ruta de Nav2 (J₂ = [M(θc) \| 0]) | Usa solo los movimientos libres y descuenta lo que la tarea 1 ya movió la torreta. **Nunca estropea la tarea 1** |
| N₁₂·u₀ | 3. Postura del brazo y de la columna | Usa lo que sobre: brazo plegado en el traslado y postura cómoda al final |

J₂ = [M(θc) | 0] porque la velocidad de la torreta (ẋ_P, ẏ_P, θ̇_p) es exactamente la matriz M
de la base aplicada a las ruedas y a φ̇. El brazo no influye en ella.

Las tres pseudoinversas usan la misma W, así que los pesos actúan en todas las tareas.

## 4. Las tres fases del movimiento

Cuando el objetivo está lejos, la referencia del efector tiene tres tramos:

| Fase | Qué pasa | ¿Quién debe trabajar? |
|---|---|---|
| **RECOGER** | El brazo se pliega dentro de la huella; la base no se mueve | El brazo |
| **TRASLADO** | La torreta sigue la ruta de Nav2 y el efector va "montado" en ella con el brazo plegado | La base |
| **APROXIMACIÓN** | La referencia del efector se mezcla suavemente desde "montado en la torreta" hasta la pose objetivo | El brazo |

Si el objetivo está cerca (menos de 1 m en planta de la base del UR10), no hay ruta: solo hay
APROXIMACIÓN.

## 5. Qué es β (la duda)

**β no es la distancia al objetivo, y no sale de la interpolación geométrica.** Es al revés:
β es una **variable de entrada** que dice "en qué fase estamos". La interpolación geométrica la
**usa** para elegir los pesos.

### Cómo se calcula β

β depende del **tiempo de la trayectoria** τ, no de la distancia. Primero hay que entender λ,
el avance de la aproximación:

$$\lambda(\tau) = s\!\left(\frac{\tau - t_{l0}}{T_c}\right), \qquad s(x) = x^3(10 - 15x + 6x^2)$$

- t_l0 es el instante en que empieza la aproximación y T_c cuánto dura.
- s(x) es el perfil quíntico: sale de 0, llega a 1 y empieza y termina con velocidad cero.
  Antes de empezar, λ = 0; al terminar, λ = 1.
- λ es la misma variable que mezcla la pose "montada en la torreta" con la pose objetivo:
  con λ = 0 la referencia es "montada" y con λ = 1 es el objetivo.

Entonces:

$$\beta(\tau) = \begin{cases}
0 & \text{en RECOGER o si no hay ruta}\\[2pt]
1 - \lambda(\tau) & \text{en TRASLADO y APROXIMACIÓN}
\end{cases}$$

En el código (`Reference.beta`):

```python
def beta(self, tau):
    """1 = la base hace el trabajo (traslado); 0 = el brazo (recoger / aproximacion)."""
    if not self.has_path or tau < self.Ta:
        return 0.0
    return 1.0 - self.lam(tau)
```

### Evolución en el tiempo

```
fase:    RECOGER |          TRASLADO           |     APROXIMACION     | FINAL
                 |                    |<------ aproximación (T_c) ---->|
λ:       0       | 0  0  0  0  0  0  0  0 ... sube 0 → 1 (quíntico) ..| 1
β:       0       | 1  1  1  1  1  1  1  1 ... baja 1 → 0 (quíntico) ..| 0
trabaja: brazo   |            base             |  base → brazo, poco a poco | brazo
```

- La aproximación empieza **antes** de que la torreta termine la ruta: se solapa con el final
  del traslado (empieza en t_l0 = T_a + T_b − T_c si cabe). Así el brazo empieza a extenderse
  mientras la base aún frena, en vez de esperar a que pare del todo.
- Al pasar de RECOGER a TRASLADO, β salta de 0 a 1. Es un salto real en los pesos, pero en ese
  instante la base está parada (el perfil quíntico de la ruta empieza con velocidad cero) y el
  brazo ya terminó de plegarse, así que no produce un tirón apreciable.

**Respuesta corta:** β es un número entre 0 y 1 que funciona como un "dial" del reparto
(1 = trabaja la base, 0 = trabaja el brazo). No mide la distancia que falta. Mide cuánto ha
avanzado la fase de aproximación en el tiempo, y baja con la misma curva suave con la que la
referencia del efector se acerca al objetivo.

### β también mueve la postura preferida (tarea 3)

```python
q_pref = beta * q_stow + (1 - beta) * q_preferida   # brazo plegado en traslado, cómodo al final
d_pref = beta * d_stow + (1 - beta) * mitad_carrera_columna
```

β también se usa para la seguridad: si β > 0.05 (la base está trabajando) y el láser ve un
obstáculo a menos de 0.62 m, la referencia se pausa.

## 6. La interpolación geométrica de los pesos (diseño propio)

Hay dos juegos de pesos fijos en `whole_body.yaml`:

| Juego | w_base | w_columna | w_brazo | Cuándo |
|---|---|---|---|---|
| w_a "trabaja el brazo" | 20 | 1 | 1 | β = 0 |
| w_b "trabaja la base" | 1 | 10 | 10 | β = 1 |

En cada ciclo de control (50 Hz), con el β de ese instante:

$$w = w_a^{\,1-\beta}\cdot w_b^{\,\beta}\qquad\text{(elemento a elemento)}$$

```python
wa, wb = np.array(self.w_arm_phase), np.array(self.w_base_phase)
w = wa ** (1 - beta) * wb ** beta
```

**Por qué geométrica y no lineal.** Los pesos actúan como proporciones (sección 2: cada motor
aporta según 1/w). Pasar de 20 a 1 "de forma pareja" es dividir por el mismo factor en cada
paso, no restar lo mismo. Tomando logaritmos:

$$\ln w = (1-\beta)\ln w_a + \beta \ln w_b$$

Es una interpolación **lineal en escala logarítmica**. Además, el resultado es siempre
positivo, y W debe ser definida positiva para que la fórmula funcione.

Con el ejemplo de juguete de la sección 2, el reparto evoluciona así:

| β | w_base | w_brazo | Aporta la base |
|---|---|---|---|
| 0 | 20 | 1 | 4.8 % |
| 0.25 | 9.46 | 1.78 | 15.8 % |
| 0.5 | 4.47 | 3.16 | 41.4 % |
| 0.75 | 2.11 | 5.62 | 72.7 % |
| 1 | 1 | 10 | 90.9 % |

## 7. Qué es teoría y qué es diseño propio

**Teoría establecida** (citable):

| Elemento | Referencia clásica |
|---|---|
| Control por velocidad resuelta con pseudoinversa | Whitney (1969), *resolved motion rate control* |
| Pseudoinversa ponderada / mínima norma ponderada | Por ejemplo, Chan y Dubey (1995), evitación de límites articulares |
| Mínimos cuadrados amortiguados (λ²I) | Nakamura y Hanafusa (1986); Wampler (1986) |
| Prioridad de tareas con proyectores al espacio nulo | Nakamura, Hanafusa y Yoshikawa (1987); Siciliano y Slotine (1991) |
| Error de orientación, perfil quíntico, slerp | Siciliano et al., *Robotics: Modelling, Planning and Control*, caps. 3 y 4 |
| Jacobiano extendido de manipulador móvil con ruedas | Por ejemplo, Bayle, Fourquet y Renaud (~2003) |

> Verifica año, revista y páginas de cada referencia antes de ponerlas en la bibliografía.

**Decisiones de diseño de este proyecto** (preséntalas como tales, no como teoría):

- Los valores de los pesos (20/1/1 y 1/10/10). Se eligieron probando, para que la base haga el
  traslado y el brazo el final.
- La interpolación geométrica w = w_a^(1−β)·w_b^β. La idea de cambiar los pesos según la fase
  sí aparece en la literatura de manipuladores móviles; esta fórmula concreta es una elección.
- La definición de β como 1 − λ (ligada al avance de la aproximación en el tiempo).
- El escalado de tiempo por error: la referencia se frena si el robot se atrasa más de 8 cm y
  se detiene a 25 cm.
- La postura plegada (q_stow) y la banda de seguridad del láser.

Redacción sugerida para la tesis:

> La redundancia del manipulador móvil (10 actuadores para una tarea de 6 GDL) se resuelve con la
> pseudoinversa ponderada y amortiguada del jacobiano extendido, dentro de un esquema de prioridad
> de tareas: la tarea principal es la pose del efector, la secundaria el seguimiento de la ruta
> planificada por Nav2 para la torreta, y la terciaria la postura del brazo. La matriz de pesos se
> adapta a la fase del movimiento mediante un parámetro β ∈ [0, 1], interpolando geométricamente
> entre un reparto que favorece la base (traslado) y otro que favorece el brazo (aproximación).

## 8. Dónde cambiar cosas

Todo está en `src/mob_rob_arm_bringup/config/whole_body.yaml`:

| Parámetro | Efecto |
|---|---|
| `weight_base`, `weight_column`, `weight_arm` | Pesos con β = 0 (aproximación) |
| `transit_weight_base`, `transit_weight_column`, `transit_weight_arm` | Pesos con β = 1 (traslado) |
| `damping` | λ del amortiguamiento |
| `k_null` | Fuerza con que el brazo va a su postura preferida (tarea 3) |

Prueba rápida: sube `weight_base` en la aproximación (por ejemplo, a 50) y la base se moverá
todavía menos al final. Baja `transit_weight_arm` a 1 y verás que en el traslado el brazo
empieza a "ayudar" y deja de ir quieto.
