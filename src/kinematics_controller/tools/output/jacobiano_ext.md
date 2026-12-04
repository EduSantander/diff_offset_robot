# Jacobiano extendido de mob\_rob\_arm (generado con sympy)

Coordenadas: $x_P, y_P$ (eje de la torreta), $\theta_c$ (chasis), $\theta_p=\theta_c+\phi$ (torreta), $d$ (columna), $q_1\dots q_6$ (UR10). Entradas $u=[\dot\alpha_L,\dot\alpha_R,\dot\phi,\dot d,\dot q_1\dots\dot q_6]^T$.

## 1. Matrices DH del UR10, $A_i = R_z(q_i)\,T_z(d_i)\,T_x(a_i)\,R_x(\alpha_i)$

$$A_1 = \left[\begin{matrix}\cos{\left(q_{1} \right)} & 0 & \sin{\left(q_{1} \right)} & 0\\\sin{\left(q_{1} \right)} & 0 & - \cos{\left(q_{1} \right)} & 0\\0 & 1 & 0 & d_{0}\\0 & 0 & 0 & 1\end{matrix}\right]$$

$$A_2 = \left[\begin{matrix}\cos{\left(q_{2} \right)} & - \sin{\left(q_{2} \right)} & 0 & - a_{1} \cos{\left(q_{2} \right)}\\\sin{\left(q_{2} \right)} & \cos{\left(q_{2} \right)} & 0 & - a_{1} \sin{\left(q_{2} \right)}\\0 & 0 & 1 & 0\\0 & 0 & 0 & 1\end{matrix}\right]$$

$$A_3 = \left[\begin{matrix}\cos{\left(q_{3} \right)} & - \sin{\left(q_{3} \right)} & 0 & - a_{2} \cos{\left(q_{3} \right)}\\\sin{\left(q_{3} \right)} & \cos{\left(q_{3} \right)} & 0 & - a_{2} \sin{\left(q_{3} \right)}\\0 & 0 & 1 & 0\\0 & 0 & 0 & 1\end{matrix}\right]$$

$$A_4 = \left[\begin{matrix}\cos{\left(q_{4} \right)} & 0 & \sin{\left(q_{4} \right)} & 0\\\sin{\left(q_{4} \right)} & 0 & - \cos{\left(q_{4} \right)} & 0\\0 & 1 & 0 & d_{3}\\0 & 0 & 0 & 1\end{matrix}\right]$$

$$A_5 = \left[\begin{matrix}\cos{\left(q_{5} \right)} & 0 & - \sin{\left(q_{5} \right)} & 0\\\sin{\left(q_{5} \right)} & 0 & \cos{\left(q_{5} \right)} & 0\\0 & -1 & 0 & d_{4}\\0 & 0 & 0 & 1\end{matrix}\right]$$

$$A_6 = \left[\begin{matrix}\cos{\left(q_{6} \right)} & - \sin{\left(q_{6} \right)} & 0 & 0\\\sin{\left(q_{6} \right)} & \cos{\left(q_{6} \right)} & 0 & 0\\0 & 0 & 1 & d_{5}\\0 & 0 & 0 & 1\end{matrix}\right]$$

## 2. Posicion del efector en el frame 0 del UR10

$${}^{0}p_E = \left[\begin{matrix}- a_{1} \cos{\left(q_{1} \right)} \cos{\left(q_{2} \right)} - a_{2} \cos{\left(q_{1} \right)} \cos{\left(q_{2} + q_{3} \right)} + d_{3} \sin{\left(q_{1} \right)} + d_{4} \sin{\left(q_{2} + q_{3} + q_{4} \right)} \cos{\left(q_{1} \right)} + d_{5} \sin{\left(q_{1} \right)} \cos{\left(q_{5} \right)} - d_{5} \sin{\left(q_{5} \right)} \cos{\left(q_{1} \right)} \cos{\left(q_{2} + q_{3} + q_{4} \right)}\\- a_{1} \sin{\left(q_{1} \right)} \cos{\left(q_{2} \right)} - a_{2} \sin{\left(q_{1} \right)} \cos{\left(q_{2} + q_{3} \right)} - d_{3} \cos{\left(q_{1} \right)} + d_{4} \sin{\left(q_{1} \right)} \sin{\left(q_{2} + q_{3} + q_{4} \right)} - d_{5} \sin{\left(q_{1} \right)} \sin{\left(q_{5} \right)} \cos{\left(q_{2} + q_{3} + q_{4} \right)} - d_{5} \cos{\left(q_{1} \right)} \cos{\left(q_{5} \right)}\\- a_{1} \sin{\left(q_{2} \right)} - a_{2} \sin{\left(q_{2} + q_{3} \right)} + d_{0} - d_{4} \cos{\left(q_{2} + q_{3} + q_{4} \right)} - d_{5} \sin{\left(q_{5} \right)} \sin{\left(q_{2} + q_{3} + q_{4} \right)}\end{matrix}\right]$$

## 3. Montaje torreta $\to$ frame 0 del UR10 y torreta en el mundo

$$T_{T0}(d) = \left[\begin{matrix}-1 & 0 & 0 & x_{K}\\0 & -1 & 0 & 0\\0 & 0 & 1 & d + z_{K} + z_{m}\\0 & 0 & 0 & 1\end{matrix}\right],\qquad T_{WT} = \left[\begin{matrix}\cos{\left(\theta_{p} \right)} & - \sin{\left(\theta_{p} \right)} & 0 & x_{P}\\\sin{\left(\theta_{p} \right)} & \cos{\left(\theta_{p} \right)} & 0 & y_{P}\\0 & 0 & 1 & h_{T}\\0 & 0 & 0 & 1\end{matrix}\right]$$

$$R_{W0} = \left[\begin{matrix}- \cos{\left(\theta_{p} \right)} & \sin{\left(\theta_{p} \right)} & 0\\- \sin{\left(\theta_{p} \right)} & - \cos{\left(\theta_{p} \right)} & 0\\0 & 0 & 1\end{matrix}\right]$$

## 4. Matriz de la base

$$\begin{bmatrix}\dot x_P\\ \dot y_P\\ \dot\theta_p\end{bmatrix} = M(\theta_c)\begin{bmatrix}\dot\alpha_L\\ \dot\alpha_R\\ \dot\phi\end{bmatrix},\quad M = \left[\begin{matrix}\frac{R d_{1} \sin{\left(\theta_{c} \right)}}{d_{2}} + \frac{R \cos{\left(\theta_{c} \right)}}{2} & - \frac{R d_{1} \sin{\left(\theta_{c} \right)}}{d_{2}} + \frac{R \cos{\left(\theta_{c} \right)}}{2} & 0\\- \frac{R d_{1} \cos{\left(\theta_{c} \right)}}{d_{2}} + \frac{R \sin{\left(\theta_{c} \right)}}{2} & \frac{R d_{1} \cos{\left(\theta_{c} \right)}}{d_{2}} + \frac{R \sin{\left(\theta_{c} \right)}}{2} & 0\\- \frac{R}{d_{2}} & \frac{R}{d_{2}} & 1\end{matrix}\right]$$

## 5. Jacobiano extendido por bloques

$$J_{ext} = \Big[\; J_P\,M(\theta_c)\;\Big|\; J_d \;\Big|\; \bar R_{W0}\;{}^{0}J_{UR10}(q) \;\Big]_{6\times 10},\qquad \bar R_{W0} = \mathrm{diag}(R_{W0}, R_{W0})$$

$$J_P = \left[\begin{matrix}1 & 0 & - r_{y}\\0 & 1 & r_{x}\\0 & 0 & 0\\0 & 0 & 0\\0 & 0 & 0\\0 & 0 & 1\end{matrix}\right],\qquad \begin{bmatrix} r_x\\ r_y\end{bmatrix} = p_{E,xy} - p_{P} = \left[\begin{matrix}a_{1} \cos{\left(q_{2} \right)} \cos{\left(q_{1} + \theta_{p} \right)} + a_{2} \cos{\left(q_{1} + \theta_{p} \right)} \cos{\left(q_{2} + q_{3} \right)} - d_{3} \sin{\left(q_{1} + \theta_{p} \right)} - d_{4} \sin{\left(q_{2} + q_{3} + q_{4} \right)} \cos{\left(q_{1} + \theta_{p} \right)} + d_{5} \sin{\left(q_{5} \right)} \cos{\left(q_{1} + \theta_{p} \right)} \cos{\left(q_{2} + q_{3} + q_{4} \right)} - d_{5} \sin{\left(q_{1} + \theta_{p} \right)} \cos{\left(q_{5} \right)} + x_{K} \cos{\left(\theta_{p} \right)}\\a_{1} \sin{\left(q_{1} + \theta_{p} \right)} \cos{\left(q_{2} \right)} + a_{2} \sin{\left(q_{1} + \theta_{p} \right)} \cos{\left(q_{2} + q_{3} \right)} + d_{3} \cos{\left(q_{1} + \theta_{p} \right)} - d_{4} \sin{\left(q_{1} + \theta_{p} \right)} \sin{\left(q_{2} + q_{3} + q_{4} \right)} + d_{5} \sin{\left(q_{5} \right)} \sin{\left(q_{1} + \theta_{p} \right)} \cos{\left(q_{2} + q_{3} + q_{4} \right)} + d_{5} \cos{\left(q_{5} \right)} \cos{\left(q_{1} + \theta_{p} \right)} + x_{K} \sin{\left(\theta_{p} \right)}\end{matrix}\right]$$

$$J_d = \begin{bmatrix}0&0&1&0&0&0\end{bmatrix}^T$$

## 6. Jacobiano geometrico del UR10 en su frame 0 (columnas $q_1\dots q_6$)

$${}^{0}J_{1} = \left[\begin{matrix}a_{1} \sin{\left(q_{1} \right)} \cos{\left(q_{2} \right)} + a_{2} \sin{\left(q_{1} \right)} \cos{\left(q_{2} + q_{3} \right)} + d_{3} \cos{\left(q_{1} \right)} - d_{4} \sin{\left(q_{1} \right)} \sin{\left(q_{2} + q_{3} + q_{4} \right)} + d_{5} \sin{\left(q_{1} \right)} \sin{\left(q_{5} \right)} \cos{\left(q_{2} + q_{3} + q_{4} \right)} + d_{5} \cos{\left(q_{1} \right)} \cos{\left(q_{5} \right)}\\- a_{1} \cos{\left(q_{1} \right)} \cos{\left(q_{2} \right)} - a_{2} \cos{\left(q_{1} \right)} \cos{\left(q_{2} + q_{3} \right)} + d_{3} \sin{\left(q_{1} \right)} + d_{4} \sin{\left(q_{2} + q_{3} + q_{4} \right)} \cos{\left(q_{1} \right)} + d_{5} \sin{\left(q_{1} \right)} \cos{\left(q_{5} \right)} - d_{5} \sin{\left(q_{5} \right)} \cos{\left(q_{1} \right)} \cos{\left(q_{2} + q_{3} + q_{4} \right)}\\0\\0\\0\\1\end{matrix}\right]$$

$${}^{0}J_{2} = \left[\begin{matrix}\left(a_{1} \sin{\left(q_{2} \right)} + a_{2} \sin{\left(q_{2} + q_{3} \right)} + d_{4} \cos{\left(q_{2} + q_{3} + q_{4} \right)} + d_{5} \sin{\left(q_{5} \right)} \sin{\left(q_{2} + q_{3} + q_{4} \right)}\right) \cos{\left(q_{1} \right)}\\\left(a_{1} \sin{\left(q_{2} \right)} + a_{2} \sin{\left(q_{2} + q_{3} \right)} + d_{4} \cos{\left(q_{2} + q_{3} + q_{4} \right)} + d_{5} \sin{\left(q_{5} \right)} \sin{\left(q_{2} + q_{3} + q_{4} \right)}\right) \sin{\left(q_{1} \right)}\\- a_{1} \cos{\left(q_{2} \right)} - a_{2} \cos{\left(q_{2} + q_{3} \right)} + d_{4} \sin{\left(q_{2} + q_{3} + q_{4} \right)} - d_{5} \sin{\left(q_{5} \right)} \cos{\left(q_{2} + q_{3} + q_{4} \right)}\\\sin{\left(q_{1} \right)}\\- \cos{\left(q_{1} \right)}\\0\end{matrix}\right]$$

$${}^{0}J_{3} = \left[\begin{matrix}\left(a_{2} \sin{\left(q_{2} + q_{3} \right)} + d_{4} \cos{\left(q_{2} + q_{3} + q_{4} \right)} + d_{5} \sin{\left(q_{5} \right)} \sin{\left(q_{2} + q_{3} + q_{4} \right)}\right) \cos{\left(q_{1} \right)}\\\left(a_{2} \sin{\left(q_{2} + q_{3} \right)} + d_{4} \cos{\left(q_{2} + q_{3} + q_{4} \right)} + d_{5} \sin{\left(q_{5} \right)} \sin{\left(q_{2} + q_{3} + q_{4} \right)}\right) \sin{\left(q_{1} \right)}\\- a_{2} \cos{\left(q_{2} + q_{3} \right)} + d_{4} \sin{\left(q_{2} + q_{3} + q_{4} \right)} - d_{5} \sin{\left(q_{5} \right)} \cos{\left(q_{2} + q_{3} + q_{4} \right)}\\\sin{\left(q_{1} \right)}\\- \cos{\left(q_{1} \right)}\\0\end{matrix}\right]$$

$${}^{0}J_{4} = \left[\begin{matrix}\left(d_{4} \cos{\left(q_{2} + q_{3} + q_{4} \right)} + d_{5} \sin{\left(q_{5} \right)} \sin{\left(q_{2} + q_{3} + q_{4} \right)}\right) \cos{\left(q_{1} \right)}\\\left(d_{4} \cos{\left(q_{2} + q_{3} + q_{4} \right)} + d_{5} \sin{\left(q_{5} \right)} \sin{\left(q_{2} + q_{3} + q_{4} \right)}\right) \sin{\left(q_{1} \right)}\\d_{4} \sin{\left(q_{2} + q_{3} + q_{4} \right)} - d_{5} \sin{\left(q_{5} \right)} \cos{\left(q_{2} + q_{3} + q_{4} \right)}\\\sin{\left(q_{1} \right)}\\- \cos{\left(q_{1} \right)}\\0\end{matrix}\right]$$

$${}^{0}J_{5} = \left[\begin{matrix}- d_{5} \left(\sin{\left(q_{1} \right)} \sin{\left(q_{5} \right)} + \cos{\left(q_{1} \right)} \cos{\left(q_{5} \right)} \cos{\left(q_{2} + q_{3} + q_{4} \right)}\right)\\- d_{5} \left(\sin{\left(q_{1} \right)} \cos{\left(q_{5} \right)} \cos{\left(q_{2} + q_{3} + q_{4} \right)} - \sin{\left(q_{5} \right)} \cos{\left(q_{1} \right)}\right)\\- d_{5} \sin{\left(q_{2} + q_{3} + q_{4} \right)} \cos{\left(q_{5} \right)}\\\sin{\left(q_{2} + q_{3} + q_{4} \right)} \cos{\left(q_{1} \right)}\\\sin{\left(q_{1} \right)} \sin{\left(q_{2} + q_{3} + q_{4} \right)}\\- \cos{\left(q_{2} + q_{3} + q_{4} \right)}\end{matrix}\right]$$

$${}^{0}J_{6} = \left[\begin{matrix}0\\0\\0\\\sin{\left(q_{1} \right)} \cos{\left(q_{5} \right)} - \sin{\left(q_{5} \right)} \cos{\left(q_{1} \right)} \cos{\left(q_{2} + q_{3} + q_{4} \right)}\\- \sin{\left(q_{1} \right)} \sin{\left(q_{5} \right)} \cos{\left(q_{2} + q_{3} + q_{4} \right)} - \cos{\left(q_{1} \right)} \cos{\left(q_{5} \right)}\\- \sin{\left(q_{5} \right)} \sin{\left(q_{2} + q_{3} + q_{4} \right)}\end{matrix}\right]$$
