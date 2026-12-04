"""
Modelo cinematico del manipulador movil mob_rob_arm (numerico, numpy, sin ROS).

Coordenadas generalizadas
    Base:    x_P, y_P  (punto P = eje de la torreta, en el mundo)
             theta_c   (orientacion del chasis)
             theta_p   (orientacion absoluta de la torreta = theta_c + phi)
    Columna: d         (junta prismatica)
    Brazo:   q1..q6    (UR10, angulos de /joint_states, tabla DH sin desfases)

Entradas (velocidades de los actuadores), 10 en total
    u = [alphaL_dot, alphaR_dot, phi_dot, d_dot, q1_dot .. q6_dot]

Tarea: twist del efector (tool0) en el mundo, x_E_dot = [v (3); w (3)].

    x_E_dot = J_ext(theta_c, theta_p, d, q) @ u
    J_ext   = J_v @ blockdiag(M(theta_c), I_7)

J_v (6x10) es el jacobiano geometrico respecto a las velocidades "virtuales"
[x_P_dot, y_P_dot, theta_p_dot, d_dot, q_dot]: la base vista como dos prismaticas
(x, y) mas una rotacional en z que pasa por P. M (3x3) es la matriz de la base
que ya usa kinematics_node.py: [x_P_dot, y_P_dot, theta_p_dot] = M(theta_c) [aL, aR, phi]_dot.
"""
import os
import numpy as np
import yaml


def load_params(path=None):
    """Lee config/mobile_manipulator.yaml (por defecto, el del paquete)."""
    if path is None:
        here = os.path.dirname(os.path.realpath(__file__))
        path = os.path.join(here, '..', 'config', 'mobile_manipulator.yaml')
        if not os.path.exists(path):
            from ament_index_python.packages import get_package_share_directory
            path = os.path.join(get_package_share_directory('kinematics_controller'),
                                'config', 'mobile_manipulator.yaml')
    with open(path) as f:
        return yaml.safe_load(f)


# ---------------------------------------------------------------- transformaciones
def rot_z(t):
    c, s = np.cos(t), np.sin(t)
    return np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]], float)


def trans(x, y, z):
    T = np.eye(4)
    T[:3, 3] = [x, y, z]
    return T


def dh(a, alpha, d, theta):
    """Matriz A_i de Denavit-Hartenberg estandar: Rz(theta) Tz(d) Tx(a) Rx(alpha)."""
    ct, st, ca, sa = np.cos(theta), np.sin(theta), np.cos(alpha), np.sin(alpha)
    return np.array([[ct, -st * ca, st * sa, a * ct],
                     [st, ct * ca, -ct * sa, a * st],
                     [0, sa, ca, d],
                     [0, 0, 0, 1]], float)


# ---------------------------------------------------------------- base
def build_M(p, theta_c):
    """[x_P_dot, y_P_dot, theta_p_dot] = M @ [alphaL_dot, alphaR_dot, phi_dot]."""
    R, d1, d2 = p['base']['R'], p['base']['d1'], p['base']['d2']
    c, s = np.cos(theta_c), np.sin(theta_c)
    return np.array([[R * c / 2 + R * d1 * s / d2, R * c / 2 - R * d1 * s / d2, 0],
                     [R * s / 2 - R * d1 * c / d2, R * s / 2 + R * d1 * c / d2, 0],
                     [-R / d2, R / d2, 1]], float)


# ---------------------------------------------------------------- cinematica directa
def fk_frames(p, x_P, y_P, theta_p, d, q):
    """
    Devuelve (T_WE, frames): T_WE pose 4x4 del efector en el mundo, y frames = lista de
    las 7 transformaciones T_W,(i-1) cuyos ejes z son las juntas columna, q1..q6.
    """
    m = p['mount']
    T = trans(x_P, y_P, p['base']['h_T']) @ rot_z(theta_p)                 # T_WT (torreta)
    T_col = T @ trans(m['column_x'], 0.0, m['column_z'])                    # eje de la columna
    T = T_col @ trans(0.0, 0.0, d + m['mount_z']) @ rot_z(m['mount_yaw'])   # frame 0 DH
    frames = [T_col]
    for (a, alpha, dd), qi in zip(p['ur10_dh'], q):
        frames.append(T)
        T = T @ dh(a, alpha, dd, qi)
    return T, frames


def fk(p, x_P, y_P, theta_p, d, q):
    """Pose 4x4 del efector (tool0 = frame 6 DH) en el mundo."""
    return fk_frames(p, x_P, y_P, theta_p, d, q)[0]


def p_from_chassis(p, x_C, y_C, theta_c):
    """Posicion de P a partir del punto medio del eje de ruedas C."""
    d1 = p['base']['d1']
    return x_C + d1 * np.cos(theta_c), y_C + d1 * np.sin(theta_c)


# ---------------------------------------------------------------- jacobianos
def jacobian_virtual(p, x_P, y_P, theta_p, d, q):
    """J_v (6x10) respecto a [x_P_dot, y_P_dot, theta_p_dot, d_dot, q1_dot..q6_dot]."""
    T_WE, frames = fk_frames(p, x_P, y_P, theta_p, d, q)
    p_E = T_WE[:3, 3]
    J = np.zeros((6, 10))
    # base: dos prismaticas (x, y) y una rotacional en z por P
    J[0, 0] = 1.0
    J[1, 1] = 1.0
    r = p_E - np.array([x_P, y_P, 0.0])
    J[:3, 2] = np.cross([0.0, 0.0, 1.0], r)
    J[5, 2] = 1.0
    # columna prismatica: [z; 0]
    J[:3, 3] = frames[0][:3, 2]
    # brazo: rotacionales [z_{i-1} x (p_E - p_{i-1}); z_{i-1}]
    for i in range(6):
        z, o = frames[i + 1][:3, 2], frames[i + 1][:3, 3]
        J[:3, 4 + i] = np.cross(z, p_E - o)
        J[3:, 4 + i] = z
    return J


def jacobian_ext(p, theta_c, x_P, y_P, theta_p, d, q):
    """J_ext (6x10) respecto a las velocidades de los actuadores u."""
    G = np.eye(10)
    G[:3, :3] = build_M(p, theta_c)
    return jacobian_virtual(p, x_P, y_P, theta_p, d, q) @ G
