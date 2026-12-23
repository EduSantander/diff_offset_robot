#!/usr/bin/env python3
"""
whole_body_controller: lleva el efector (ur10_tool0) a una pose 6D moviendo base y brazo
con el jacobiano extendido J_ext (6x10).

Modo 'whole_body' (por defecto): TODO el movimiento lo ejecuta el control con J_ext.
  1. Nav2 SOLO planifica (planner_server, accion compute_path_to_pose) una ruta libre de
     obstaculos hasta una pose de aproximacion de la torreta. No se usa su controlador (DWB).
  2. Se construye una trayectoria de referencia continua del efector, en tres tramos:
       RECOGER       el brazo va a una postura plegada (dentro de la huella), base quieta
       TRASLADO      el efector viaja "montado" en la torreta a lo largo de la ruta
       APROXIMACION  al final del traslado se mezcla suavemente hacia la pose objetivo
  3. Ley de control (cinematica, con prioridad de tareas; ver solve()):
       u = J1^+ x1 + (J2 N1)^+ (x2 - J2 J1^+ x1) + N12 u0
     tarea 1 (x1, 6): el efector sigue la trayectoria (prealimentacion + kp * error), J1 = J_ext;
     tarea 2 (x2, 3): la torreta sigue la ruta de Nav2, J2 = [M | 0], solo en el espacio nulo N1;
     tarea 3 (u0, 10): postura del brazo y de la columna, en el espacio nulo de 1 y 2 (N12).
     J^+ = W^-1 J^T (J W^-1 J^T + lambda^2 I)^-1: pseudoinversa ponderada y amortiguada.
     Los pesos W cambian con el tramo (beta): en el traslado la base es "barata"; al final, el brazo.
  4. Seguridad: si el laser ve algo dentro de la huella la referencia se pausa; si sigue
     bloqueado se pide una ruta nueva.

Modo 'hybrid' (comparacion): Nav2 completo (planificador + DWB) acerca la base y despues
J_ext lleva el efector a la pose final.

u = [alphaL_dot, alphaR_dot, phi_dot, d_dot, q1_dot..q6_dot] (los 10 motores).
Mientras actua publica /whole_body/active = true (kinematics_node y la torreta ceden el mando).
Topicos: /ee_goal (PoseStamped, map)  /ee_goal/cancel (Empty)  /whole_body/status (String)
         /whole_body/home (PoseStamped, map): lleva la TORRETA a esa pose (x, y, yaw) y el brazo a
           su postura preferida (columna a media carrera); la usa el banco de pruebas como inicio fijo.
         /whole_body/debug (Float64MultiArray): datos numericos del lazo, campos en DEBUG_FIELDS.
"""
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import PoseStamped, Twist
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import Float64MultiArray, Bool, Empty, String
from nav2_msgs.action import NavigateToPose, ComputePathToPose
from action_msgs.msg import GoalStatus, GoalStatusArray
from controller_manager_msgs.srv import SwitchController
from tf2_ros import Buffer, TransformListener

from kinematics_controller import mobile_manipulator_model as mm
from rcl_interfaces.msg import SetParametersResult

# Campos de /whole_body/debug (en este orden). Los usa el banco de pruebas (benchmark.py).
DEBUG_FIELDS = (
    ['t', 'state', 'phase', 'tau', 'T_end', 'beta', 'scale', 'blocked', 'replans',
     'ep_x', 'ep_y', 'ep_z', 'eo_ang', 'eb_x', 'eb_y', 'eb_th']
    + [f'u{i}' for i in range(10)]
    + ['ee_x', 'ee_y', 'ee_z', 'ref_x', 'ref_y', 'ref_z', 'refb_x', 'refb_y', 'refb_th',
       'x_P', 'y_P', 'th_p', 'th_c', 'd'] + [f'q{i}' for i in range(1, 7)]
    + ['scan_min', 'manip', 'path_len', 'e_fin', 'a_fin'])
PHASE_CODES = {'RECOGER': 1, 'TRASLADO': 2, 'APROXIMACION': 3, 'FINAL': 4}
STATE_CODES = {'IDLE': 0, 'PLAN': 1, 'NAV': 2, 'SWITCH_IN': 3, 'TRACK': 4, 'HOLD': 5, 'SWITCH_OUT': 6}


# ---------------------------------------------------------------------- utilidades
def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def quat_to_R(q):
    n = math.sqrt(q.x**2 + q.y**2 + q.z**2 + q.w**2) or 1.0
    x, y, z, w = q.x / n, q.y / n, q.z / n, q.w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rot_to_quat(R):
    """Matriz de rotacion -> cuaternion (x, y, z, w), robusto tambien para giros de 180 grados."""
    tr = np.trace(R)
    if tr > 0:
        S = math.sqrt(tr + 1.0) * 2
        return ((R[2, 1] - R[1, 2]) / S, (R[0, 2] - R[2, 0]) / S, (R[1, 0] - R[0, 1]) / S, 0.25 * S)
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    S = math.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k]) * 2
    q = [0.0, 0.0, 0.0, (R[k, j] - R[j, k]) / S]
    q[i] = 0.25 * S
    q[j] = (R[j, i] + R[i, j]) / S
    q[k] = (R[k, i] + R[i, k]) / S
    return tuple(q)


def rot_log(R):
    """Vector de rotacion (eje * angulo) de R."""
    c = np.clip((np.trace(R) - 1) / 2, -1.0, 1.0)
    ang = math.acos(c)
    if ang < 1e-9:
        return np.zeros(3)
    if ang > math.pi - 1e-6:                       # 180 grados: eje desde la diagonal
        k = np.argmax(np.diag(R))
        axis = R[:, k] + np.eye(3)[k]
        return axis / np.linalg.norm(axis) * ang
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2 * math.sin(ang))
    return w * ang


def rot_exp(v):
    ang = np.linalg.norm(v)
    if ang < 1e-12:
        return np.eye(3)
    k = v / ang
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * K @ K


def smooth(s):
    """Perfil quintico 0->1 con velocidad y aceleracion nulas en los extremos."""
    s = min(1.0, max(0.0, s))
    return s * s * s * (10 - 15 * s + 6 * s * s)


def interp_pose(T0, T1, lam):
    """Interpolacion de poses: posicion lineal, orientacion por la geodesica (slerp)."""
    T = np.eye(4)
    T[:3, 3] = (1 - lam) * T0[:3, 3] + lam * T1[:3, 3]
    T[:3, :3] = T0[:3, :3] @ rot_exp(lam * rot_log(T0[:3, :3].T @ T1[:3, :3]))
    return T


def orientation_error(R, R_d):
    """Error de orientacion (Siciliano): e_o = 1/2 (n x n_d + s x s_d + a x a_d)."""
    return 0.5 * sum(np.cross(R[:, i], R_d[:, i]) for i in range(3))


def pose_angle(R, R_d):
    return math.acos(np.clip((np.trace(R.T @ R_d) - 1) / 2, -1.0, 1.0))


# ---------------------------------------------------------------------- referencia
class Reference:
    """Trayectoria de referencia del efector y de la base en funcion del tiempo interno tau."""

    def __init__(self, node, st, T_goal, path_xy, base_goal):
        self.n = node
        p = node.p
        _, x0, y0, th0, d0, q0 = st
        self.T_goal = T_goal
        self.base0 = np.array([x0, y0, th0])
        T0 = mm.fk(p, x0, y0, th0, d0, q0)
        self.has_path = path_xy is not None
        if not self.has_path:
            # objetivo al alcance: solo APROXIMACION, base sujeta (tarea secundaria)
            self.Ta, self.Tb = 0.0, 0.0
            self.Tc = node.duration(T0, T_goal)
            self.tl0, self.tl1 = 0.0, self.Tc
            self.T_end = self.Tc
            self.T0 = T0
            return
        # --- ruta: remuestreo cada 0.1 m y suavizado ---
        pts = self.resample(np.asarray(path_xy, float), 0.10)
        pts[0] = [x0, y0]
        self.s = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))]
        self.pts = pts
        self.L = float(self.s[-1])
        self.th0 = th0
        self.dth = wrap(base_goal[2] - th0)
        # --- tiempos de cada tramo ---
        self.T0 = T0
        self.Ta = node.duration(T0, self.carried(self.base0))                       # RECOGER
        # TRASLADO: el perfil quintico tiene un pico de 1.875 veces la velocidad media,
        # asi que la duracion se calcula para que el PICO sea la velocidad de traslado.
        self.Tb = max(1.875 * self.L / node.v_transit, 1.875 * abs(self.dth) / node.w_transit, 1.0)
        self.Tc = node.duration(self.carried(self.base_at(1.0)), T_goal)            # APROXIMACION
        if self.Tc >= self.Tb:
            self.tl0 = self.Ta
        else:
            self.tl0 = self.Ta + self.Tb - self.Tc
        self.tl1 = self.tl0 + self.Tc
        self.T_end = max(self.Ta + self.Tb, self.tl1)

    @staticmethod
    def resample(P, step):
        seg = np.linalg.norm(np.diff(P, axis=0), axis=1)
        s = np.r_[0.0, np.cumsum(seg)]
        if s[-1] < 1e-6:
            return P[[0, -1]]
        ss = np.linspace(0, s[-1], max(2, int(s[-1] / step) + 1))
        R = np.c_[np.interp(ss, s, P[:, 0]), np.interp(ss, s, P[:, 1])]
        if len(R) > 4:                                   # media movil (quita el "escalonado")
            K = np.ones(5) / 5
            sm = np.c_[np.convolve(np.pad(R[:, 0], 2, mode='edge'), K, 'valid'),
                       np.convolve(np.pad(R[:, 1], 2, mode='edge'), K, 'valid')]
            sm[0], sm[-1] = R[0], R[-1]
            R = sm
        return R

    def carried(self, b):
        """Pose del efector con el brazo plegado y la torreta en b = (x_P, y_P, theta_p)."""
        n = self.n
        return mm.fk(n.p, b[0], b[1], b[2], n.d_stow, n.q_stow)

    def base_at(self, frac):
        """Pose de la torreta a una fraccion [0, 1] del recorrido de la ruta."""
        sq = frac * self.L
        x = np.interp(sq, self.s, self.pts[:, 0])
        y = np.interp(sq, self.s, self.pts[:, 1])
        return np.array([x, y, self.th0 + frac * self.dth])

    def base(self, tau):
        if not self.has_path:
            return self.base0
        if tau <= self.Ta:
            return self.base0
        return self.base_at(smooth((tau - self.Ta) / self.Tb))

    def lam(self, tau):
        return smooth((tau - self.tl0) / self.Tc) if self.Tc > 0 else 1.0

    def ee(self, tau):
        tau = min(tau, self.T_end)
        if not self.has_path:
            return interp_pose(self.T0, self.T_goal, self.lam(tau))
        if tau < self.Ta:
            return interp_pose(self.T0, self.carried(self.base0), smooth(tau / self.Ta))
        return interp_pose(self.carried(self.base(tau)), self.T_goal, self.lam(tau))

    def beta(self, tau):
        """1 = la base hace el trabajo (traslado); 0 = el brazo (recoger / aproximacion)."""
        if not self.has_path or tau < self.Ta:
            return 0.0
        return 1.0 - self.lam(tau)

    def phase(self, tau):
        if self.has_path and tau < self.Ta:
            return 'RECOGER'
        if self.has_path and self.lam(tau) <= 0.0:
            return 'TRASLADO'
        if tau < self.T_end:
            return 'APROXIMACION'
        return 'FINAL'


# ---------------------------------------------------------------------- nodo
class WholeBodyController(Node):
    IDLE, PLAN, NAV, SWITCH_IN, TRACK, HOLD, SWITCH_OUT = ('IDLE', 'PLAN', 'NAV', 'SWITCH_IN', 'TRACK',
                                                          'HOLD', 'SWITCH_OUT')

    def __init__(self):
        super().__init__('whole_body_controller')
        P = self.declare_parameter
        self.mode = P('mode', 'whole_body').value                 # whole_body | hybrid
        self.rate = P('rate', 50.0).value
        # pesos (mas alto = ese motor se mueve menos): "brazo trabaja" y "base trabaja"
        self.w_arm_phase = (P('weight_base', 20.0).value, P('weight_column', 1.0).value, P('weight_arm', 1.0).value)
        self.w_base_phase = (P('transit_weight_base', 1.0).value, P('transit_weight_column', 10.0).value,
                             P('transit_weight_arm', 10.0).value)
        # ley de control
        self.kp_pos = P('kp_pos', 1.0).value
        self.kp_ori = P('kp_ori', 1.0).value
        self.kp_base = P('kp_base', 1.0).value                    # seguimiento de la ruta (espacio nulo)
        self.max_lin = P('max_lin_speed', 0.15).value             # m/s del efector (referencia)
        self.max_ang = P('max_ang_speed', 0.4).value              # rad/s del efector (referencia)
        self.v_transit = P('transit_speed', 0.15).value           # m/s de la torreta en el traslado
        self.w_transit = P('transit_turn_speed', 0.3).value       # rad/s de la torreta en el traslado
        self.damping = P('damping', 0.02).value
        self.k_null = P('k_null', 0.2).value
        self.q_pref = np.array(P('arm_preferred', [0.0, -1.57, 1.57, -1.57, -1.57, 0.0]).value)
        self.q_stow = np.array(P('arm_stow', [0.0, -1.57, 0.0, -1.57, -1.57, 0.0]).value)
        self.d_stow = P('column_stow', 0.0).value
        # limites de los motores
        self.max_wheel = P('max_wheel_speed', 1.5).value
        self.max_phi = P('max_phi_speed', 0.5).value
        self.max_column = P('max_column_speed', 0.08).value
        self.max_joint = P('max_joint_speed', 0.6).value
        # seguimiento: si el error crece, la referencia se frena (escalado de tiempo)
        self.err_slow = P('error_slow', 0.05).value              # m: empieza a frenar
        self.err_stop = P('error_stop', 0.15).value              # m: referencia detenida
        # llegada
        self.tol_pos = P('tol_pos', 0.01).value
        self.tol_ori = math.radians(P('tol_ori_deg', 1.0).value)
        self.settle_time = P('settle_time', 0.5).value
        # al llegar, seguir sujetando el efector (la base de Gazebo deriva un poco si nadie la sujeta);
        # se suelta con un objetivo nuevo, /ee_goal/cancel, el teleop o un goal de Nav2
        self.hold_on_arrival = P('hold_on_arrival', True).value
        self.stall_timeout = P('stall_timeout', 30.0).value       # s sin que avance la referencia -> fallo
        # aproximacion de la base
        self.reach_near = P('reach_near', 1.0).value
        self.approach_dist = P('approach_dist', 0.75).value
        # seguridad
        self.stop_radius = P('stop_radius', 0.62).value
        self.self_radius = P('self_radius', 0.55).value           # m: mas cerca = el propio robot (LiDAR)           # m: laser dentro de esto -> pausa
        self.replan_after = P('replan_after', 4.0).value          # s bloqueado -> ruta nueva
        self.map_frame = P('map_frame', 'map').value
        self.base_frame = P('base_frame', 'base_link').value
        self.turret_frame = P('turret_frame', 'top_base_link').value
        cm = P('arm_controller_manager', '/arm_controller_manager').value

        self.p = mm.load_params()
        self.joint_names = [self.p['column_joint']] + self.p['arm_joints']
        self.d_lim = (self.p['mount']['d_min'], self.p['mount']['d_max'])
        self.js = {}
        self.scan_min = float('inf')

        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.create_subscription(JointState, '/joint_states', self.js_cb, 20)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, '/ee_goal', self.goal_cb, 10)
        self.create_subscription(PoseStamped, '/whole_body/home', self.home_cb, 10)
        self.create_subscription(Empty, '/ee_goal/cancel', lambda _: self.finish('CANCELADO'), 10)
        self.create_subscription(Twist, P('teleop_topic', '/cmd_vel_teleop').value, self.teleop_cb, 10)
        self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', self.nav_status_cb, 10)
        self.pub_wheels = self.create_publisher(Float64MultiArray, '/wheel_controller/commands', 10)
        self.pub_phi = self.create_publisher(Float64MultiArray, '/platform_controller/commands', 10)
        self.pub_arm = self.create_publisher(Float64MultiArray, '/arm_velocity_controller/commands', 10)
        self.pub_active = self.create_publisher(Bool, '/whole_body/active', 10)
        self.pub_status = self.create_publisher(String, '/whole_body/status', 10)
        self.pub_ref = self.create_publisher(PoseStamped, '/whole_body/ee_reference', 10)
        self.pub_debug = self.create_publisher(Float64MultiArray, '/whole_body/debug', 50)
        self.add_on_set_parameters_callback(self.on_params)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.planner = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.switch_cli = self.create_client(SwitchController, cm + '/switch_controller')

        self.state = self.IDLE
        self.vel_active = False       # arm_velocity_controller activo (vs. controladores de trayectoria)
        self.goal = None              # pose 4x4 objetivo del efector
        self.base_goal = None         # (x_P, y_P, theta_p) de aproximacion
        self.base_override = None     # pose fija de la torreta (orden /whole_body/home)
        self.replans = 0
        self.goal_count = 0           # numero de ordenes recibidas (aparece en /whole_body/status)
        self.last_manip = float('nan')
        self.ref = None
        self.tau = 0.0
        self.seq = 0                  # identifica la peticion vigente (Nav2 / planificador)
        self.nav_handle = None
        self.t_start = None
        self.t_in_tol = None
        self.t_blocked = None
        self.replanning = False
        self.last_err = (float('nan'), float('nan'))
        self.phase_txt = ''
        self.result = ''
        self.create_timer(1.0 / self.rate, self.step)
        self.create_timer(0.5, self.publish_status)
        self.get_logger().info(f'whole_body_controller listo (modo {self.mode}): manda una pose a /ee_goal')

    # ------------------------------------------------------------------ entradas
    def js_cb(self, msg):
        self.js.update(zip(msg.name, msg.position))

    def scan_cb(self, msg):
        r = np.asarray(msg.ranges, float)
        ok = np.isfinite(r) & (r > max(msg.range_min, self.self_radius))   # cada LiDAR ve al otro
        self.scan_min = float(r[ok].min()) if ok.any() else float('inf')

    def teleop_cb(self, msg):
        moving = abs(msg.linear.x) + abs(msg.linear.y) + abs(msg.angular.z) > 1e-3
        if moving and self.state == self.HOLD:
            self.release('teleop')

    def nav_status_cb(self, msg):
        active = any(s.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING) for s in msg.status_list)
        if active and self.state == self.HOLD:
            self.release('goal de Nav2')

    def release(self, who):
        """Deja de sujetar el efector y devuelve el mando (conserva el resultado de la llegada)."""
        res = self.result
        self.get_logger().info(f'Mando liberado por {who}.')
        self.finish(res + f' (liberado por {who})')

    def goal_cb(self, msg):
        if msg.header.frame_id not in ('', self.map_frame):
            self.get_logger().error(f'/ee_goal debe venir en el frame {self.map_frame}')
            return
        if self.state in (self.SWITCH_IN, self.SWITCH_OUT):
            self.get_logger().warn('Cambiando controladores; reenvia el objetivo en un momento.')
            return
        st = self.read_state()
        if st is None:
            self.get_logger().error('Sin TF o joint_states todavia; objetivo descartado.')
            return
        T = np.eye(4)
        T[:3, :3] = quat_to_R(msg.pose.orientation)
        T[:3, 3] = [msg.pose.position.x, msg.pose.position.y, msg.pose.position.z]
        self.base_override = None
        self.start_goal(st, T)

    def home_cb(self, msg):
        """Torreta a una pose fija y brazo a su postura preferida (inicio estandar del banco de pruebas)."""
        if msg.header.frame_id not in ('', self.map_frame) or self.state in (self.SWITCH_IN, self.SWITCH_OUT):
            self.get_logger().warn('/whole_body/home ignorado (frame incorrecto o cambiando controladores).')
            return
        st = self.read_state()
        if st is None:
            self.get_logger().error('Sin TF o joint_states todavia; home descartado.')
            return
        x, y, th = msg.pose.position.x, msg.pose.position.y, yaw_of(msg.pose.orientation)
        self.base_override = np.array([x, y, th])
        T = mm.fk(self.p, x, y, th, 0.5 * sum(self.d_lim), self.q_pref)
        self.get_logger().info(f'Home: torreta a ({x:.2f}, {y:.2f}, {math.degrees(th):.0f} deg).')
        self.start_goal(st, T, home=True)

    def on_params(self, params):
        for prm in params:
            if prm.name == 'mode':
                if prm.value not in ('whole_body', 'hybrid'):
                    return SetParametersResult(successful=False, reason='mode: whole_body | hybrid')
                if self.state not in (self.IDLE, self.HOLD):
                    return SetParametersResult(successful=False, reason='solo en IDLE o HOLD')
                self.mode = prm.value
                self.get_logger().info(f'Modo cambiado a {self.mode}.')
        return SetParametersResult(successful=True)

    def start_goal(self, st, T, home=False):
        if self.state != self.IDLE:
            self.get_logger().info('Nuevo objetivo: se reemplaza el anterior.')
        self.goal, self.result = T, ''
        self.seq += 1
        self.goal_count += 1
        self.replans = 0
        self.cancel_nav()
        far = self.needs_base_approach(st)
        if self.mode == 'hybrid' and not home:      # home siempre con cuerpo completo (inicio identico)
            if far and self.vel_active:          # soltar el brazo antes de que Nav2 mueva la base
                self.publish_zero()
                self.state = self.SWITCH_OUT
                self.switch(False, lambda ok: (self.set_vel(False), self.start_nav(self.read_state() or st)))
            elif far:
                self.start_nav(st)
            else:
                self.start_tracking_with_switch(st, None)
            return
        # modo whole_body
        if far:
            self.request_path(st)
        else:
            self.get_logger().info('Objetivo al alcance: solo aproximacion con J_ext.')
            self.start_tracking_with_switch(st, None)

    # ------------------------------------------------------------------ estado del robot
    def read_state(self):
        try:
            tb = self.tf.lookup_transform(self.map_frame, self.base_frame, Time())
            tt = self.tf.lookup_transform(self.map_frame, self.turret_frame, Time())
        except Exception:
            return None
        if any(n not in self.js for n in self.joint_names):
            return None
        th_c = yaw_of(tb.transform.rotation)
        th_p = yaw_of(tt.transform.rotation)
        x_P, y_P = tb.transform.translation.x, tb.transform.translation.y   # eje de la torreta
        d = self.js[self.joint_names[0]]
        q = np.array([self.js[n] for n in self.joint_names[1:]])
        return th_c, x_P, y_P, th_p, d, q

    def ur_base_xy(self, st):
        _, x_P, y_P, th_p, _, _ = st
        xk = self.p['mount']['column_x']
        return np.array([x_P + xk * math.cos(th_p), y_P + xk * math.sin(th_p)])

    def needs_base_approach(self, st):
        if self.base_override is not None:
            b = self.base_override
            return math.hypot(b[0] - st[1], b[1] - st[2]) > 0.03 or abs(wrap(b[2] - st[3])) > math.radians(2)
        return np.linalg.norm(self.goal[:2, 3] - self.ur_base_xy(st)) > self.reach_near

    def approach_pose(self, st):
        """Pose de la torreta desde la que el UR10 alcanza el objetivo con holgura."""
        if self.base_override is not None:
            return self.base_override.copy()
        t = self.goal[:2, 3]
        psi = math.atan2(t[1] - st[2], t[0] - st[1])            # mirar hacia el objetivo
        back = self.p['mount']['column_x'] + self.approach_dist
        return np.array([t[0] - back * math.cos(psi), t[1] - back * math.sin(psi), psi])

    def duration(self, T0, T1):
        """Duracion de un movimiento del efector a la velocidad maxima de referencia."""
        dp = np.linalg.norm(T1[:3, 3] - T0[:3, 3])
        da = pose_angle(T0[:3, :3], T1[:3, :3])
        return max(1.875 * dp / self.max_lin, 1.875 * da / self.max_ang, 1.0)   # pico = maximo

    # ------------------------------------------------------------------ planificador de Nav2
    def request_path(self, st, replan=False):
        self.base_goal = self.approach_pose(st)
        gx, gy, psi = self.base_goal
        if not self.planner.wait_for_server(timeout_sec=2.0):
            self.finish('FALLO: planificador de Nav2 no disponible')
            return
        g = ComputePathToPose.Goal()
        g.goal.header.frame_id = self.map_frame
        g.goal.pose.position.x, g.goal.pose.position.y = float(gx), float(gy)
        g.goal.pose.orientation.z, g.goal.pose.orientation.w = math.sin(psi / 2), math.cos(psi / 2)
        g.use_start = False
        if not replan:
            self.state = self.PLAN
        else:
            self.replans += 1
        self.replanning = replan
        seq = self.seq
        self.get_logger().info(f'{"Re" if replan else ""}planificando ruta de la torreta hasta '
                               f'({gx:.2f}, {gy:.2f}, {math.degrees(psi):.0f} deg)...')
        self.planner.send_goal_async(g).add_done_callback(lambda f: self.path_accepted(f, seq))

    def path_accepted(self, fut, seq):
        h = fut.result()
        if seq != self.seq:
            return
        if not h.accepted:
            self.finish('FALLO: el planificador rechazo la peticion')
            return
        h.get_result_async().add_done_callback(lambda f: self.path_done(f, seq))

    def path_done(self, fut, seq):
        if seq != self.seq:
            return
        res = fut.result()
        poses = res.result.path.poses if res.status == GoalStatus.STATUS_SUCCEEDED else []
        if len(poses) < 2:
            if self.replanning:
                self.get_logger().warn('Sin ruta alternativa; sigo esperando.')
                self.replanning, self.t_blocked = False, self.get_clock().now()
                return
            self.finish('FALLO: no hay ruta libre hasta la pose de aproximacion')
            return
        path = [(ps.pose.position.x, ps.pose.position.y) for ps in poses]
        st = self.read_state()
        if st is None:
            self.finish('FALLO: sin estado del robot')
            return
        L = float(np.sum(np.linalg.norm(np.diff(np.array(path), axis=0), axis=1)))
        self.get_logger().info(f'Ruta de {L:.2f} m ({len(path)} puntos).')
        if self.replanning:
            self.replanning, self.t_blocked = False, None
            self.ref, self.tau = Reference(self, st, self.goal, path, self.base_goal), 0.0
            self.t_start = self.get_clock().now()
            return
        self.start_tracking_with_switch(st, path)

    # ------------------------------------------------------------------ modo hibrido: Nav2 completo
    def start_nav(self, st):
        self.base_goal = self.approach_pose(st)
        gx, gy, psi = self.base_goal
        if not self.nav.wait_for_server(timeout_sec=2.0):
            self.finish('FALLO: Nav2 no disponible')
            return
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = self.map_frame
        g.pose.pose.position.x, g.pose.pose.position.y = float(gx), float(gy)
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(psi / 2), math.cos(psi / 2)
        self.state = self.NAV
        seq = self.seq
        self.get_logger().info(f'[hibrido] Nav2 lleva la torreta a ({gx:.2f}, {gy:.2f}, {math.degrees(psi):.0f} deg).')
        self.nav.send_goal_async(g).add_done_callback(lambda f: self.nav_accepted(f, seq))

    def nav_accepted(self, fut, seq):
        h = fut.result()
        if self.state != self.NAV or seq != self.seq:
            return
        if not h.accepted:
            self.finish('FALLO: Nav2 rechazo la pose de aproximacion')
            return
        self.nav_handle = h
        h.get_result_async().add_done_callback(lambda f: self.nav_done(f, seq))

    def nav_done(self, fut, seq):
        if self.state != self.NAV or seq != self.seq:
            return
        self.nav_handle = None
        if fut.result().status == GoalStatus.STATUS_SUCCEEDED:
            st = self.read_state()
            self.start_tracking_with_switch(st, None)
        else:
            self.finish(f'FALLO: Nav2 termino con estado {fut.result().status}')

    def cancel_nav(self):
        if self.nav_handle is not None:
            self.nav_handle.cancel_goal_async()
            self.nav_handle = None

    # ------------------------------------------------------------------ controladores
    def switch(self, to_velocity, on_done):
        req = SwitchController.Request()
        vel, traj = ['arm_velocity_controller'], ['arm_controller', 'column_controller']
        req.activate_controllers, req.deactivate_controllers = (vel, traj) if to_velocity else (traj, vel)
        req.strictness = SwitchController.Request.BEST_EFFORT
        req.activate_asap = True
        if not self.switch_cli.wait_for_service(timeout_sec=2.0):
            self.get_logger().error('Servicio switch_controller no disponible.')
            on_done(False)
            return
        self.switch_cli.call_async(req).add_done_callback(lambda f: on_done(bool(f.result() and f.result().ok)))

    def set_vel(self, on):
        self.vel_active = on

    def start_switch_in(self, then):
        self.state = self.SWITCH_IN

        def done(ok):
            if self.state != self.SWITCH_IN:
                return
            if not ok:
                self.finish('FALLO: no se pudo activar arm_velocity_controller')
                return
            self.vel_active = True
            then()
        self.switch(True, done)

    def start_tracking_with_switch(self, st, path):
        if self.vel_active:                         # ya en velocidad: solo cambia la referencia
            self.start_tracking(st, path)
            return
        self.start_switch_in(lambda: self.start_tracking(self.read_state() or st, path))

    def start_tracking(self, st, path):
        self.ref = Reference(self, st, self.goal, path, self.base_goal)
        self.tau = 0.0
        self.state = self.TRACK
        self.t_start = self.get_clock().now()
        self.t_in_tol = self.t_blocked = None
        self.t_progress, self.tau_progress = self.t_start, 0.0
        r = self.ref
        self.get_logger().info(f'Trayectoria: recoger {r.Ta:.1f} s, traslado {r.Tb:.1f} s, '
                               f'aproximacion {r.Tc:.1f} s (total {r.T_end:.1f} s).')

    def finish(self, result):
        """Detiene todo y devuelve el mando."""
        if self.state == self.IDLE and result == 'CANCELADO':
            return
        self.seq += 1
        self.cancel_nav()
        self.publish_zero()
        self.result = result
        self.get_logger().info(f'Fin: {result}')
        if self.vel_active or self.state == self.SWITCH_IN:
            self.state = self.SWITCH_OUT
            self.switch(False, lambda ok: (self.set_vel(False), self.set_idle()))
        else:
            self.set_idle()

    def set_idle(self):
        self.state = self.IDLE
        self.ref = None
        self.pub_active.publish(Bool(data=False))

    def publish_zero(self):
        self.pub_wheels.publish(Float64MultiArray(data=[0.0, 0.0]))
        self.pub_phi.publish(Float64MultiArray(data=[0.0]))
        self.pub_arm.publish(Float64MultiArray(data=[0.0] * 7))

    # ------------------------------------------------------------------ lazo de control
    def step(self):
        whole = self.mode == 'whole_body' and self.state in (self.PLAN, self.SWITCH_IN)
        active = self.state in (self.TRACK, self.HOLD, self.SWITCH_OUT) or whole
        self.pub_active.publish(Bool(data=active))
        if self.state == self.PLAN or (self.state == self.SWITCH_IN and self.mode == 'whole_body'):
            self.publish_zero()                     # base quieta mientras se planifica
        if self.state not in (self.TRACK, self.HOLD):
            return
        st = self.read_state()
        if st is None:
            self.publish_zero()
            return
        now = self.get_clock().now()
        last = getattr(self, 't_last_step', None)
        self.t_last_step = now
        dt = min(0.2, max(0.0, (now - last).nanoseconds * 1e-9)) if last is not None else 1.0 / self.rate
        th_c, x_P, y_P, th_p, d, q = st
        r = self.ref
        T = mm.fk(self.p, x_P, y_P, th_p, d, q)

        # referencia actual y prealimentacion (derivada numerica de la referencia)
        T_ref = r.ee(self.tau)
        e_p = T_ref[:3, 3] - T[:3, 3]
        e_o = orientation_error(T[:3, :3], T_ref[:3, :3])
        b_ref = r.base(self.tau)
        e_b = np.array([b_ref[0] - x_P, b_ref[1] - y_P, wrap(b_ref[2] - th_p)])

        # escalado de tiempo: si el robot se queda atras, la referencia espera
        err = max(np.linalg.norm(e_p), np.linalg.norm(e_b[:2]) if r.has_path else 0.0)
        scale = np.clip((self.err_stop - err) / (self.err_stop - self.err_slow), 0.0, 1.0)
        beta = r.beta(self.tau)
        blocked = beta > 0.05 and self.scan_min < self.stop_radius
        if blocked:
            scale = 0.0
            self.t_blocked = self.t_blocked or now
            if (not self.replanning and (now - self.t_blocked).nanoseconds * 1e-9 > self.replan_after):
                self.get_logger().warn(f'Obstaculo a {self.scan_min:.2f} m: busco otra ruta.')
                self.request_path(st, replan=True)
        else:
            self.t_blocked = None

        h = 0.02
        T_next = r.ee(self.tau + h)
        v_ff = (T_next[:3, 3] - T_ref[:3, 3]) / h * scale
        w_ff = T_ref[:3, :3] @ rot_log(T_ref[:3, :3].T @ T_next[:3, :3]) / h * scale
        b_next = r.base(self.tau + h)
        vb_ff = np.array([b_next[0] - b_ref[0], b_next[1] - b_ref[1], wrap(b_next[2] - b_ref[2])]) / h * scale
        self.tau += dt * scale
        self.dbg = (np.linalg.norm(e_p), np.linalg.norm(e_b[:2]), math.degrees(e_b[2]), scale, self.tau, r.T_end)

        # tarea 1: efector -> referencia (prealimentacion + correccion proporcional)
        xdot = np.r_[v_ff + self.kp_pos * e_p, w_ff + self.kp_ori * e_o]
        # tarea 2: torreta (x_P, y_P, theta_p) sobre la ruta
        vb = vb_ff + self.kp_base * e_b
        # tarea 3 (lo que quede libre): postura del brazo y de la columna
        q_pref = beta * self.q_stow + (1 - beta) * self.q_pref
        d_pref = beta * self.d_stow + (1 - beta) * 0.5 * sum(self.d_lim)
        u0 = np.r_[0.0, 0.0, 0.0, self.k_null * (d_pref - d), self.k_null * (q_pref - q)]
        # pesos: del reparto "trabaja el brazo" (beta=0) al "trabaja la base" (beta=1)
        wa, wb = np.array(self.w_arm_phase), np.array(self.w_base_phase)
        w = wa ** (1 - beta) * wb ** beta
        winv = np.r_[[1 / w[0]] * 3, 1 / w[1], [1 / w[2]] * 6]
        u = self.solve(st, xdot, vb, winv, u0)
        self.pub_wheels.publish(Float64MultiArray(data=[float(u[0]), float(u[1])]))
        self.pub_phi.publish(Float64MultiArray(data=[float(u[2])]))
        self.pub_arm.publish(Float64MultiArray(data=[float(x) for x in u[3:]]))
        self.publish_reference(T_ref)

        # llegada (error respecto al objetivo final)
        e_fin = np.linalg.norm(self.goal[:3, 3] - T[:3, 3])
        a_fin = pose_angle(T[:3, :3], self.goal[:3, :3])
        dbg = ([now.nanoseconds * 1e-9, STATE_CODES[self.state], PHASE_CODES.get(r.phase(self.tau), 0),
                self.tau, r.T_end, beta, scale, float(blocked), self.replans],
               e_p, [pose_angle(T[:3, :3], T_ref[:3, :3])], e_b, u, T[:3, 3], T_ref[:3, 3], b_ref,
               [x_P, y_P, th_p, th_c, d], q,
               [self.scan_min if math.isfinite(self.scan_min) else -1.0, self.last_manip,
                getattr(r, 'L', 0.0), e_fin, a_fin])
        self.pub_debug.publish(Float64MultiArray(data=[float(v) for part in dbg for v in part]))
        self.last_err = (e_fin, math.degrees(a_fin))
        self.phase_txt = r.phase(self.tau) + (' (pausa: obstaculo)' if blocked else '')
        if self.state == self.HOLD:
            return
        if self.tau >= r.T_end and e_fin < self.tol_pos and a_fin < self.tol_ori:
            self.t_in_tol = self.t_in_tol or now
            if (now - self.t_in_tol).nanoseconds * 1e-9 >= self.settle_time:
                res = f'LLEGO: error {e_fin * 1000:.1f} mm, {math.degrees(a_fin):.2f} deg'
                if self.hold_on_arrival:
                    self.result = res
                    self.state = self.HOLD
                    self.get_logger().info(f'{res}. Mantengo la pose (cancela, usa el teleop o manda otro objetivo).')
                else:
                    self.finish(res)
                return
        else:
            self.t_in_tol = None
        # estancamiento: la referencia no avanza (o ya termino y el efector no converge)
        if self.tau > self.tau_progress + 0.5 or blocked:
            self.t_progress, self.tau_progress = now, self.tau
        if (now - self.t_progress).nanoseconds * 1e-9 > self.stall_timeout:
            self.finish(f'FALLO: sin avance en {self.stall_timeout:.0f} s '
                        f'(error {e_fin * 1000:.0f} mm, {math.degrees(a_fin):.1f} deg)')

    def pinv(self, J, Wi):
        """Pseudoinversa ponderada y amortiguada: W^-1 J^T (J W^-1 J^T + lambda^2 I)^-1."""
        A = J @ Wi @ J.T + (self.damping ** 2) * np.eye(J.shape[0])
        return Wi @ J.T @ np.linalg.inv(A)

    def solve(self, st, xdot, vb, winv, u0):
        """
        Prioridad de tareas (Nakamura / Siciliano):
          u = J1^+ x1 + (J2 N1)^+ (x2 - J2 J1^+ x1) + N12 u0
        J1 = J_ext (efector, 6x10); J2 = [M(theta_c) | 0] (torreta, 3x10); N1, N12 proyectores
        al espacio nulo de la tarea 1 y de las tareas 1+2. Con limites de velocidad y topes de la columna.
        """
        th_c, x_P, y_P, th_p, d, q = st
        J1 = mm.jacobian_ext(self.p, th_c, x_P, y_P, th_p, d, q)
        J2 = np.hstack([mm.build_M(self.p, th_c), np.zeros((3, 7))])
        Ja6 = J1[:, 4:]                                 # columnas del UR10: manipulabilidad del brazo
        self.last_manip = float(abs(np.linalg.det(Ja6)))
        I = np.eye(10)
        lim = np.r_[self.max_wheel, self.max_wheel, self.max_phi, self.max_column, [self.max_joint] * 6]
        free = np.ones(10, bool)
        for _ in range(3):
            Wi = np.diag(winv * free)
            J1p = self.pinv(J1, Wi)
            u = J1p @ xdot
            N1 = I - J1p @ J1
            J2N = J2 @ N1
            u = u + self.pinv(J2N, Wi) @ (vb - J2 @ u)
            Ja = np.vstack([J1, J2])
            u = u + (I - self.pinv(Ja, Wi) @ Ja) @ (u0 * free)
            at_low = d <= self.d_lim[0] + 1e-3 and u[3] < 0
            at_high = d >= self.d_lim[1] - 1e-3 and u[3] > 0
            if free[3] and (at_low or at_high):
                free[3] = False
                continue
            break
        s = np.max(np.abs(u) / lim)
        return u / s if s > 1.0 else u

    # ------------------------------------------------------------------ salidas
    def publish_reference(self, T):
        m = PoseStamped()
        m.header.frame_id = self.map_frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, T[:3, 3])
        o = m.pose.orientation
        o.x, o.y, o.z, o.w = rot_to_quat(T[:3, :3])
        self.pub_ref.publish(m)

    def publish_status(self):
        txt = self.state
        if self.state == self.HOLD:
            txt += f' | error al objetivo {self.last_err[0] * 1000:.0f} mm, {self.last_err[1]:.1f} deg'
        if self.state == self.TRACK:
            txt += (f' {self.phase_txt} | error al objetivo {self.last_err[0] * 1000:.0f} mm, '
                    f'{self.last_err[1]:.1f} deg')
            if getattr(self, 'dbg', None):
                ep, eb, eth, sc, tau, T = self.dbg
                txt += (f' | seguimiento efector {ep * 1000:.0f} mm, base {eb * 1000:.0f} mm {eth:.1f} deg,'
                        f' escala {sc:.2f}, t_ref {tau:.1f}/{T:.1f} s')
        txt += f' | objetivo #{self.goal_count}'
        if self.result:
            txt += f' | ultimo: {self.result}'
        self.pub_status.publish(String(data=txt))


def main(args=None):
    rclpy.init(args=args)
    node = WholeBodyController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_zero()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
