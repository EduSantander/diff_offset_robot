# Anexo: jacobiano extendido $J_{ext}$ completo (6x10)

$\dot x_E = [v_x, v_y, v_z, \omega_x, \omega_y, \omega_z]^T = J_{ext}\,u$, con $u = [\dot\alpha_L, \dot\alpha_R, \dot\phi, \dot d, \dot q_1 \dots \dot q_6]^T$. De los 60 elementos, 37 son distintos de cero. Notacion: $s_{i} = \sin q_i$, $c_{23} = \cos(q_2+q_3)$, $s_{234} = \sin(q_2+q_3+q_4)$, $s_c = \sin\theta_c$, $c_p = \cos\theta_p$, $s_{p1} = \sin(\theta_p + q_1)$, etc. Parametros: base $R, d_1, d_2$; montaje $x_K$; UR10 $d_0, a_1, a_2, d_3, d_4, d_5$. $J_{ext}$ no depende de $x_P, y_P$ (solo de la posicion relativa efector--torreta).

## Columna 1: $\dot\alpha_L$

$$J_{1,1} \;(v_x) = \frac{R \left(2 a_{1} c_{2} s_{p1} + 2 a_{2} c_{23} s_{p1} + 2 c_{234} d_{5} s_{5} s_{p1} + 2 c_{5} c_{p1} d_{5} + c_{c} d_{2} + 2 c_{p1} d_{3} + 2 d_{1} s_{c} - 2 d_{4} s_{234} s_{p1} + 2 s_{p} x_{K}\right)}{2 d_{2}}$$

$$J_{2,1} \;(v_y) = \frac{R \left(- 2 c_{c} d_{1} - 2 c_{p} x_{K} + 2 c_{p} \left(- a_{1} c_{1} c_{2} - a_{2} c_{1} c_{23} - c_{1} c_{234} d_{5} s_{5} + c_{1} d_{4} s_{234} + c_{5} d_{5} s_{1} + d_{3} s_{1}\right) + d_{2} s_{c} + 2 s_{p} \left(a_{1} c_{2} s_{1} + a_{2} c_{23} s_{1} + c_{1} c_{5} d_{5} + c_{1} d_{3} + c_{234} d_{5} s_{1} s_{5} - d_{4} s_{1} s_{234}\right)\right)}{2 d_{2}}$$

$$J_{6,1} \;(\omega_z) = - \frac{R}{d_{2}}$$

$J_{3,1}, J_{4,1}, J_{5,1} = 0$

## Columna 2: $\dot\alpha_R$

$$J_{1,2} \;(v_x) = \frac{R \left(- 2 a_{1} c_{2} s_{p1} - 2 a_{2} c_{23} s_{p1} - 2 c_{234} d_{5} s_{5} s_{p1} - 2 c_{5} c_{p1} d_{5} + c_{c} d_{2} - 2 c_{p1} d_{3} - 2 d_{1} s_{c} + 2 d_{4} s_{234} s_{p1} - 2 s_{p} x_{K}\right)}{2 d_{2}}$$

$$J_{2,2} \;(v_y) = \frac{R \left(2 a_{1} c_{2} c_{p1} + 2 a_{2} c_{23} c_{p1} + 2 c_{234} c_{p1} d_{5} s_{5} - 2 c_{5} d_{5} s_{p1} + 2 c_{c} d_{1} - 2 c_{p1} d_{4} s_{234} + 2 c_{p} x_{K} + d_{2} s_{c} - 2 d_{3} s_{p1}\right)}{2 d_{2}}$$

$$J_{6,2} \;(\omega_z) = \frac{R}{d_{2}}$$

$J_{3,2}, J_{4,2}, J_{5,2} = 0$

## Columna 3: $\dot\phi$

$$J_{1,3} \;(v_x) = - a_{1} c_{2} s_{p1} - a_{2} c_{23} s_{p1} - c_{234} d_{5} s_{5} s_{p1} - c_{5} c_{p1} d_{5} - c_{p1} d_{3} + d_{4} s_{234} s_{p1} - s_{p} x_{K}$$

$$J_{2,3} \;(v_y) = a_{1} c_{2} c_{p1} + a_{2} c_{23} c_{p1} + c_{234} c_{p1} d_{5} s_{5} - c_{5} d_{5} s_{p1} - c_{p1} d_{4} s_{234} + c_{p} x_{K} - d_{3} s_{p1}$$

$$J_{6,3} \;(\omega_z) = 1$$

$J_{3,3}, J_{4,3}, J_{5,3} = 0$

## Columna 4: $\dot d$

$$J_{3,4} \;(v_z) = 1$$

$J_{1,4}, J_{2,4}, J_{4,4}, J_{5,4}, J_{6,4} = 0$

## Columna 5: $\dot q_1$

$$J_{1,5} \;(v_x) = - a_{1} c_{2} s_{p1} - a_{2} c_{23} s_{p1} - c_{234} d_{5} s_{5} s_{p1} - c_{5} c_{p1} d_{5} - c_{p1} d_{3} + d_{4} s_{234} s_{p1}$$

$$J_{2,5} \;(v_y) = a_{1} c_{2} c_{p1} + a_{2} c_{23} c_{p1} + c_{234} c_{p1} d_{5} s_{5} - c_{5} d_{5} s_{p1} - c_{p1} d_{4} s_{234} - d_{3} s_{p1}$$

$$J_{6,5} \;(\omega_z) = 1$$

$J_{3,5}, J_{4,5}, J_{5,5} = 0$

## Columna 6: $\dot q_2$

$$J_{1,6} \;(v_x) = - c_{p1} \left(a_{1} s_{2} + a_{2} s_{23} + c_{234} d_{4} + d_{5} s_{234} s_{5}\right)$$

$$J_{2,6} \;(v_y) = - s_{p1} \left(a_{1} s_{2} + a_{2} s_{23} + c_{234} d_{4} + d_{5} s_{234} s_{5}\right)$$

$$J_{3,6} \;(v_z) = - a_{1} c_{2} - a_{2} c_{23} - c_{234} d_{5} s_{5} + d_{4} s_{234}$$

$$J_{4,6} \;(\omega_x) = - s_{p1}$$

$$J_{5,6} \;(\omega_y) = c_{p1}$$

$J_{6,6} = 0$

## Columna 7: $\dot q_3$

$$J_{1,7} \;(v_x) = - c_{p1} \left(a_{2} s_{23} + c_{234} d_{4} + d_{5} s_{234} s_{5}\right)$$

$$J_{2,7} \;(v_y) = - s_{p1} \left(a_{2} s_{23} + c_{234} d_{4} + d_{5} s_{234} s_{5}\right)$$

$$J_{3,7} \;(v_z) = - a_{2} c_{23} - c_{234} d_{5} s_{5} + d_{4} s_{234}$$

$$J_{4,7} \;(\omega_x) = - s_{p1}$$

$$J_{5,7} \;(\omega_y) = c_{p1}$$

$J_{6,7} = 0$

## Columna 8: $\dot q_4$

$$J_{1,8} \;(v_x) = - c_{p1} \left(c_{234} d_{4} + d_{5} s_{234} s_{5}\right)$$

$$J_{2,8} \;(v_y) = - s_{p1} \left(c_{234} d_{4} + d_{5} s_{234} s_{5}\right)$$

$$J_{3,8} \;(v_z) = - c_{234} d_{5} s_{5} + d_{4} s_{234}$$

$$J_{4,8} \;(\omega_x) = - s_{p1}$$

$$J_{5,8} \;(\omega_y) = c_{p1}$$

$J_{6,8} = 0$

## Columna 9: $\dot q_5$

$$J_{1,9} \;(v_x) = d_{5} \left(c_{234} c_{5} c_{p1} + s_{5} s_{p1}\right)$$

$$J_{2,9} \;(v_y) = d_{5} \left(c_{234} c_{5} s_{p1} - c_{p1} s_{5}\right)$$

$$J_{3,9} \;(v_z) = - c_{5} d_{5} s_{234}$$

$$J_{4,9} \;(\omega_x) = - c_{p1} s_{234}$$

$$J_{5,9} \;(\omega_y) = - s_{234} s_{p1}$$

$$J_{6,9} \;(\omega_z) = - c_{234}$$

## Columna 10: $\dot q_6$

$$J_{4,10} \;(\omega_x) = c_{234} c_{p1} s_{5} - c_{5} s_{p1}$$

$$J_{5,10} \;(\omega_y) = c_{234} s_{5} s_{p1} + c_{5} c_{p1}$$

$$J_{6,10} \;(\omega_z) = - s_{234} s_{5}$$

$J_{1,10}, J_{2,10}, J_{3,10} = 0$

# Ejemplo numerico: $J_{ext}$ en la pose home

$\theta_c = \theta_p = 0$ (chasis y torreta mirando a $+x$), $d = 0$, $q = [0, -\pi/2, 0, -\pi/2, 0, 0]$ (brazo vertical). Efector en $p_E = [0.368, 0.256, 2.841]$ m.

| | $\dot\alpha_L$ | $\dot\alpha_R$ | $\dot\phi$ | $\dot d$ | $\dot q_1$ | $\dot q_2$ | $\dot q_3$ | $\dot q_4$ | $\dot q_5$ | $\dot q_6$ |
|---|---|---|---|---|---|---|---|---|---|---|
| $v_x$ | 0.1659 | -0.0072 | -0.2561 | 0.0000 | -0.2561 | 1.3000 | 0.6880 | 0.1157 | -0.0922 | 0.0000 |
| $v_y$ | -0.1961 | 0.1961 | 0.3683 | 0.0000 | 0.0000 | 0.0000 | 0.0000 | 0.0000 | 0.0000 | 0.0000 |
| $v_z$ | 0.0000 | 0.0000 | 0.0000 | 1.0000 | 0.0000 | 0.0000 | 0.0000 | 0.0000 | 0.0000 | 0.0000 |
| $\omega_x$ | 0.0000 | 0.0000 | 0.0000 | 0.0000 | 0.0000 | 0.0000 | 0.0000 | 0.0000 | 0.0000 | 0.0000 |
| $\omega_y$ | 0.0000 | 0.0000 | 0.0000 | 0.0000 | 0.0000 | 1.0000 | 1.0000 | 1.0000 | 0.0000 | 1.0000 |
| $\omega_z$ | -0.3378 | 0.3378 | 1.0000 | 0.0000 | 1.0000 | 0.0000 | 0.0000 | 0.0000 | 1.0000 | 0.0000 |

Lectura rapida: la columna $\dot d$ es $[0,0,1,0,0,0]^T$ (la columna solo sube el efector); las ruedas y $\dot\phi$ no generan $v_z$ ni $\omega_x, \omega_y$; $\dot\phi$ mueve el efector tangencialmente alrededor del eje de la torreta ($v = \omega_z \times r$) y lo hace girar ($\omega_z = 1$).
