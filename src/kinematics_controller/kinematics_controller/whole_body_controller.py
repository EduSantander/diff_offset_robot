#!/usr/bin/env python3
"""
whole_body_controller: lleva el efector (ur10_tool0) a una pose 6D moviendo base y brazo.

Flujo (hibrido):
  1. Llega una pose objetivo en /ee_goal (PoseStamped, frame map).
  2. Si el objetivo esta LEJOS del alcance del brazo, Nav2 lleva la torreta a una pose de
     aproximacion (esquivando obstaculos). Si esta cerca, se salta este paso.
  3. Control cinematico con el jacobiano extendido (J_ext, 6x10), en lazo cerrado:
        u = J_W^+ (K e) + (I - J_W^+ J) u_0
     u = [alphaL_dot, alphaR_dot, phi_dot, d_dot, q1_dot..q6_dot] (los 10 motores),
     e = error de posicion y orientacion del efector, K ganancia proporcional (sin PID),
     W pesos: la base "cuesta" mas que el brazo, asi el brazo hace casi todo el trabajo.
  4. Al llegar (error < tolerancia) se detiene todo y se devuelve el mando a los nodos de
     siempre (teleop/Nav2 para la base, controladores de trayectoria para el brazo).

Mientras actua el paso 3 publica /whole_body/active = true; kinematics_node y
platform_orientation_controller dejan de mandar ruedas y torreta.

Topicos:  /ee_goal (PoseStamped)  /ee_goal/cancel (Empty)  /whole_body/status (String)
"""
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.time import Time

from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, Bool, Empty, String
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus
from controller_manager_msgs.srv import SwitchController
from tf2_ros import Buffer, TransformListener

from kinematics_controller import mobile_manipulator_model as mm


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def quat_to_R(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def orientation_error(R, R_d):
    """Error de orientacion (Siciliano): e_o = 1/2 (n x n_d + s x s_d + a x a_d)."""
    return 0.5 * sum(np.cross(R[:, i], R_d[:, i]) for i in range(3))


def angle_between(R, R_d):
    c = np.clip((np.trace(R.T @ R_d) - 1) / 2, -1.0, 1.0)
    return math.acos(c)


class WholeBodyController(Node):
    IDLE, NAV, SWITCH_IN, TRACK, SWITCH_OUT = 'IDLE', 'NAV', 'SWITCH_IN', 'TRACK', 'SWITCH_OUT'

    def __init__(self):
        super().__init__('whole_body_controller')
        P = self.declare_parameter
        self.rate = P('rate', 50.0).value
        # pesos de la pseudoinversa (mas alto = ese motor se mueve menos)
        self.w_base = P('weight_base', 20.0).value
        self.w_column = P('weight_column', 1.0).value
        self.w_arm = P('weight_arm', 1.0).value
        # ley de control
        self.kp_pos = P('kp_pos', 1.0).value
        self.kp_ori = P('kp_ori', 1.0).value
        self.max_lin = P('max_lin_speed', 0.15).value          # m/s del efector
        self.max_ang = P('max_ang_speed', 0.4).value           # rad/s del efector
        self.damping = P('damping', 0.02).value                # minimos cuadrados amortiguados
        self.k_null = P('k_null', 0.2).value                   # tarea secundaria (espacio nulo)
        self.q_pref = np.array(P('arm_preferred', [0.0, -1.57, 1.57, -1.57, -1.57, 0.0]).value)
        # limites de los motores
        self.max_wheel = P('max_wheel_speed', 1.5).value       # rad/s
        self.max_phi = P('max_phi_speed', 0.5).value           # rad/s
        self.max_column = P('max_column_speed', 0.08).value    # m/s
        self.max_joint = P('max_joint_speed', 0.6).value       # rad/s
        # llegada
        self.tol_pos = P('tol_pos', 0.01).value                # m
        self.tol_ori = math.radians(P('tol_ori_deg', 1.0).value)
        self.settle_time = P('settle_time', 0.5).value         # s dentro de tolerancia
        self.track_timeout = P('track_timeout', 90.0).value    # s
        # aproximacion con Nav2
        self.use_nav = P('use_nav', True).value
        self.reach_near = P('reach_near', 1.0).value           # m: objetivo "cerca" del UR10
        self.approach_dist = P('approach_dist', 0.75).value    # m: objetivo delante del UR10
        self.map_frame = P('map_frame', 'map').value
        self.base_frame = P('base_frame', 'base_link').value
        self.turret_frame = P('turret_frame', 'top_base_link').value
        cm = P('arm_controller_manager', '/arm_controller_manager').value

        self.p = mm.load_params()
        self.joint_names = [self.p['column_joint']] + self.p['arm_joints']
        self.d_lim = (self.p['mount']['d_min'], self.p['mount']['d_max'])
        self.js = {}

        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.create_subscription(JointState, '/joint_states', self.js_cb, 20)
        self.create_subscription(PoseStamped, '/ee_goal', self.goal_cb, 10)
        self.create_subscription(Empty, '/ee_goal/cancel', lambda _: self.finish('CANCELADO'), 10)
        self.pub_wheels = self.create_publisher(Float64MultiArray, '/wheel_controller/commands', 10)
        self.pub_phi = self.create_publisher(Float64MultiArray, '/platform_controller/commands', 10)
        self.pub_arm = self.create_publisher(Float64MultiArray, '/arm_velocity_controller/commands', 10)
        self.pub_active = self.create_publisher(Bool, '/whole_body/active', 10)
        self.pub_status = self.create_publisher(String, '/whole_body/status', 10)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.switch_cli = self.create_client(SwitchController, cm + '/switch_controller')

        self.state = self.IDLE
        self.goal = None              # (p_d, R_d)
        self.nav_handle = None
        self.nav_seq = 0              # identifica el goal de Nav2 vigente
        self.t_start = None
        self.t_in_tol = None
        self.last_err = (float('nan'), float('nan'))
        self.result = ''
        self.create_timer(1.0 / self.rate, self.step)
        self.create_timer(0.5, self.publish_status)
        self.get_logger().info('whole_body_controller listo: manda una pose a /ee_goal')

    # ------------------------------------------------------------------ entradas
    def js_cb(self, msg):
        self.js.update(zip(msg.name, msg.position))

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
        if self.state != self.IDLE:
            self.get_logger().info('Nuevo objetivo: se reemplaza el anterior.')
        self.goal = (np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z]),
                     quat_to_R(self.normalized(msg.pose.orientation)))
        self.result = ''
        far = self.use_nav and self.needs_base_approach(st)
        if self.state == self.TRACK:
            if not far:                       # sigue en J_ext con el objetivo nuevo
                self.t_start, self.t_in_tol = self.get_clock().now(), None
                return
            # lejos: soltar el brazo (controladores de trayectoria) y luego Nav2
            self.publish_zero()
            self.state = self.SWITCH_OUT
            self.switch(False, lambda ok: self.start_nav(self.read_state() or st))
            return
        self.cancel_nav()
        if far:
            self.start_nav(st)
        else:
            self.get_logger().info('Objetivo al alcance: control J_ext directo.')
            self.start_switch_in()

    @staticmethod
    def normalized(o):
        n = math.sqrt(o.x**2 + o.y**2 + o.z**2 + o.w**2) or 1.0
        o.x, o.y, o.z, o.w = o.x / n, o.y / n, o.z / n, o.w / n
        return o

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
        dist = np.linalg.norm(self.goal[0][:2] - self.ur_base_xy(st))
        return dist > self.reach_near

    # ------------------------------------------------------------------ fase 1: Nav2
    def start_nav(self, st):
        t = self.goal[0][:2]
        psi = math.atan2(t[1] - st[2], t[0] - st[1])            # mirar hacia el objetivo
        back = self.p['mount']['column_x'] + self.approach_dist
        gx, gy = t[0] - back * math.cos(psi), t[1] - back * math.sin(psi)
        if not self.nav.wait_for_server(timeout_sec=2.0):
            self.get_logger().error('Nav2 no disponible.')
            self.finish('FALLO: Nav2 no disponible', switch=False)
            return
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = self.map_frame
        g.pose.pose.position.x, g.pose.pose.position.y = gx, gy
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(psi / 2), math.cos(psi / 2)
        self.state = self.NAV
        self.nav_seq += 1
        seq = self.nav_seq
        self.get_logger().info(f'Objetivo lejos: Nav2 lleva la torreta a ({gx:.2f}, {gy:.2f}, '
                               f'{math.degrees(psi):.0f} deg).')
        self.nav.send_goal_async(g).add_done_callback(lambda f: self.nav_accepted(f, seq))

    def nav_accepted(self, fut, seq):
        h = fut.result()
        if self.state != self.NAV or seq != self.nav_seq:
            return
        if not h.accepted:
            self.finish('FALLO: Nav2 rechazo la pose de aproximacion', switch=False)
            return
        self.nav_handle = h
        h.get_result_async().add_done_callback(lambda f: self.nav_done(f, seq))

    def nav_done(self, fut, seq):
        if self.state != self.NAV or seq != self.nav_seq:
            return
        self.nav_handle = None
        status = fut.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('Base en posicion: empieza el control J_ext.')
            self.start_switch_in()
        else:
            self.finish(f'FALLO: Nav2 termino con estado {status}', switch=False)

    def cancel_nav(self):
        if self.nav_handle is not None:
            self.nav_handle.cancel_goal_async()
            self.nav_handle = None

    # ------------------------------------------------------------------ cambio de controladores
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

    def start_switch_in(self):
        self.state = self.SWITCH_IN

        def done(ok):
            if self.state != self.SWITCH_IN:
                return
            if not ok:
                self.finish('FALLO: no se pudo activar arm_velocity_controller')
                return
            self.state = self.TRACK
            self.t_start = self.get_clock().now()
            self.t_in_tol = None
        self.switch(True, done)

    def finish(self, result, switch=True):
        """Detiene todo y devuelve el mando."""
        if self.state == self.IDLE and not result.startswith('FALLO'):
            return
        self.cancel_nav()
        self.publish_zero()
        self.result = result
        self.get_logger().info(f'Fin: {result}')
        if switch and self.state in (self.TRACK, self.SWITCH_IN):
            self.state = self.SWITCH_OUT
            self.switch(False, lambda ok: self.set_idle())
        else:
            self.set_idle()

    def set_idle(self):
        self.state = self.IDLE
        self.goal = None
        self.pub_active.publish(Bool(data=False))

    # ------------------------------------------------------------------ fase 2: J_ext
    def publish_zero(self):
        self.pub_wheels.publish(Float64MultiArray(data=[0.0, 0.0]))
        self.pub_phi.publish(Float64MultiArray(data=[0.0]))
        self.pub_arm.publish(Float64MultiArray(data=[0.0] * 7))

    def step(self):
        active = self.state in (self.TRACK, self.SWITCH_OUT)
        self.pub_active.publish(Bool(data=active))
        if self.state != self.TRACK:
            return
        st = self.read_state()
        if st is None:
            self.publish_zero()
            return
        th_c, x_P, y_P, th_p, d, q = st
        T = mm.fk(self.p, x_P, y_P, th_p, d, q)
        p_d, R_d = self.goal
        e_p = p_d - T[:3, 3]
        e_o = orientation_error(T[:3, :3], R_d)
        ang = angle_between(T[:3, :3], R_d)
        self.last_err = (float(np.linalg.norm(e_p)), math.degrees(ang))

        # llegada
        now = self.get_clock().now()
        if np.linalg.norm(e_p) < self.tol_pos and ang < self.tol_ori:
            self.t_in_tol = self.t_in_tol or now
            if (now - self.t_in_tol).nanoseconds * 1e-9 >= self.settle_time:
                self.finish(f'LLEGO: error {np.linalg.norm(e_p) * 1000:.1f} mm, {math.degrees(ang):.2f} deg')
                return
        else:
            self.t_in_tol = None
        if (now - self.t_start).nanoseconds * 1e-9 > self.track_timeout:
            self.finish(f'FALLO: tiempo agotado (error {np.linalg.norm(e_p) * 1000:.0f} mm, '
                        f'{math.degrees(ang):.1f} deg)')
            return

        # velocidad deseada del efector: proporcional al error, saturada
        v = self.kp_pos * e_p
        w = self.kp_ori * e_o
        v *= min(1.0, self.max_lin / (np.linalg.norm(v) + 1e-12))
        w *= min(1.0, self.max_ang / (np.linalg.norm(w) + 1e-12))
        xdot = np.r_[v, w]

        u = self.solve(st, xdot)
        self.pub_wheels.publish(Float64MultiArray(data=[float(u[0]), float(u[1])]))
        self.pub_phi.publish(Float64MultiArray(data=[float(u[2])]))
        self.pub_arm.publish(Float64MultiArray(data=[float(x) for x in u[3:]]))

    def solve(self, st, xdot):
        """u = J_W^+ xdot + (I - J_W^+ J) u0, con pesos, amortiguamiento y limites."""
        th_c, x_P, y_P, th_p, d, q = st
        J = mm.jacobian_ext(self.p, th_c, x_P, y_P, th_p, d, q)
        winv = np.r_[[1 / self.w_base] * 3, 1 / self.w_column, [1 / self.w_arm] * 6]
        # tarea secundaria: brazo hacia una postura comoda y columna hacia el centro de su recorrido
        u0 = np.zeros(10)
        u0[3] = self.k_null * (0.5 * sum(self.d_lim) - d)
        u0[4:] = self.k_null * (self.q_pref - q)
        lim = np.r_[self.max_wheel, self.max_wheel, self.max_phi, self.max_column, [self.max_joint] * 6]
        free = np.ones(10, bool)
        for _ in range(3):              # bloquear la columna si esta en su tope y empuja hacia fuera
            Wi = np.diag(winv * free)
            A = J @ Wi @ J.T + (self.damping ** 2) * np.eye(6)
            Jp = Wi @ J.T @ np.linalg.inv(A)
            u = Jp @ xdot + (np.eye(10) - Jp @ J) @ (u0 * free)
            at_low = d <= self.d_lim[0] + 1e-3 and u[3] < 0
            at_high = d >= self.d_lim[1] - 1e-3 and u[3] > 0
            if free[3] and (at_low or at_high):
                free[3] = False
                continue
            break
        # saturacion: se escala todo el vector (se conserva la direccion del movimiento)
        s = np.max(np.abs(u) / lim)
        return u / s if s > 1.0 else u

    # ------------------------------------------------------------------ estado
    def publish_status(self):
        txt = self.state
        if self.state == self.TRACK:
            txt += f' | error {self.last_err[0] * 1000:.0f} mm, {self.last_err[1]:.1f} deg'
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
