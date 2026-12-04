#!/usr/bin/env python3
"""
platform_orientation_controller
--------------------------------
Controla la orientacion ABSOLUTA de la plataforma superior (theta_p).
VERSIÓN CON TF2: Elimina la deriva (drift) leyendo la orientación 
real del chasis desde el sistema de coordenadas global (ej. 'map').

Logica de control (cinematica, proporcional):
    phi_dot = theta_p_dot_ff + Kp*error - omega_c_real

Relacion usada:  theta_p = theta_c + phi   (phi = theta_p - theta_c)
                 phi_dot = theta_p_dot - omega_c

MODOS:
  - Con objetivo (/goal_pose): proporcional hacia ese yaw absoluto.
  - Sin objetivo y hold_when_no_goal=True: MANTIENE la orientacion actual de
    la plataforma (lazo cerrado, sin deriva). Si ademas follow_cmd_vel_rate=True,
    el angular.z de /cmd_vel mueve ese objetivo (q/e del teleop).
  - Sin objetivo y hold_when_no_goal=False (defecto): comportamiento anterior.
"""
import math

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped, Twist
from action_msgs.msg import GoalStatusArray
from std_msgs.msg import Float64MultiArray, String, Bool

from tf2_ros import Buffer, TransformListener
from tf2_ros import LookupException, ConnectivityException, ExtrapolationException


def wrap_to_pi(angle):
    """Envuelve un angulo a [-pi, pi] -- error angular mas corto."""
    return math.atan2(math.sin(angle), math.cos(angle))


class PlatformOrientationController(Node):

    def __init__(self):
        super().__init__('platform_orientation_controller')

        # R y d2 los seguimos usando SOLO para obtener omega_c (velocidad de giro instantánea)
        self.R = self.declare_parameter('wheel_radius', 0.055).value
        self.d2 = self.declare_parameter('d2', 0.36).value

        self.Kp_theta_p = self.declare_parameter('Kp_theta_p', 1.5).value
        self.max_phi_dot = self.declare_parameter('max_phi_dot', 3.0).value
        self.platform_cmd_topic = self.declare_parameter(
            'platform_cmd_topic', '/platform_controller/commands').value

        # Entrada de velocidad angular de la plataforma (teleop / Nav2)
        self.cmd_vel_topic = self.declare_parameter('cmd_vel_topic', '/cmd_vel_teleop').value
        self.follow_cmd_vel = self.declare_parameter('follow_cmd_vel_rate', False).value
        # False = comportamiento anterior (sin goal solo cancela omega_c). True = mantener la orientacion.
        self.hold_when_no_goal = self.declare_parameter('hold_when_no_goal', False).value

        # True: este nodo solo actua mientras Nav2 tiene un goal activo.
        # Fuera de Nav2 no publica nada (la plataforma obedece al teleop via kinematics_node).
        self.nav_gated = self.declare_parameter('nav_gated', False).value
        # True: mientras Nav2 tiene un goal activo este nodo NO publica (la torreta la
        # controla Nav2 via kinematics_node). Al terminar retoma el mantenimiento de phi.
        self.yield_to_nav = self.declare_parameter('yield_to_nav', False).value
        self.nav_active = False

        # True: sin goal, la plataforma MANTIENE su phi (orientacion respecto al chasis).
        # El angular.z del teleop (q/e) la mueve; al soltarlo guarda el phi del momento.
        self.hold_phi = self.declare_parameter('hold_phi', False).value
        self.Kp_phi = self.declare_parameter('Kp_phi', 2.0).value
        self._phi_target = None
        self.phi_deadband = self.declare_parameter('phi_deadband', 0.01).value  # rad
        # Tope SOLO para la correccion de mantener phi (no limita q/e del teleop).
        # Bajo para no sacudir al chasis con los 212 kg de la torreta.
        self.hold_max_phi_dot = self.declare_parameter('hold_max_phi_dot', 0.3).value  # rad/s
        self.goal_stale_s = self.declare_parameter('goal_stale_s', 3.0).value
        self._goal_time = None

        # NUEVO: Marcos de referencia (Frames)
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        # El marco global por defecto será 'odom', pero cambiará a 'map' si Nav2 lo indica
        self.global_frame = 'odom' 

        self.theta_c = 0.0        # Ahora vendrá de TF2, no de integración ciega
        self.omega_c = 0.0        
        self.phi = 0.0            
        self.theta_p_target = None  # objetivo absoluto (goal_pose)
        self._hold_target = None    # objetivo de mantenimiento (sin goal)
        self.theta_p_dot_cmd = 0.0  # yaw rate pedido por /cmd_vel
        # Si no llega /cmd_vel en cmd_vel_timeout s, se ignora el ultimo angular.z (si no, la torreta
        # seguiria girando con el ultimo giro de Nav2, p. ej. un 'spin' fallido). 0.0 = sin timeout.
        self.cmd_vel_timeout = self.declare_parameter('cmd_vel_timeout', 0.5).value
        self._last_cmd_time = None
        self._last_time = self.get_clock().now()
        self._log_timer = 0.0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(JointState, '/joint_states', self.joint_states_cb, 10)
        self.create_subscription(PoseStamped, '/goal_pose', self.goal_pose_cb, 10)
        self.create_subscription(Twist, self.cmd_vel_topic, self.cmd_vel_cb, 10)
        self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status',
                                 self.nav_status_cb, 10)
        # Con el control J_ext activo (whole_body_controller) la torreta la manda ese nodo.
        self.wb_active = False
        self.create_subscription(Bool, '/whole_body/active', self.wb_active_cb, 10)

        self.pub_platform = self.create_publisher(
            Float64MultiArray, self.platform_cmd_topic, 10)
        self.pub_debug = self.create_publisher(String, '/platform_debug', 10)

        self.get_logger().info("platform_orientation_controller con TF2 (Cero Deriva) LISTO.")

    # ----------------------------------------------------------
    #                   CALLBACKS ROS
    # ----------------------------------------------------------
    def joint_states_cb(self, msg):
        """
        Calculamos dt y obtenemos las posiciones/velocidades relativas.
        Ya NO integramos theta_c aquí.
        """
        now = self.get_clock().now()
        dt = (now - self._last_time).nanoseconds * 1e-9
        self._last_time = now

        try:
            iL = msg.name.index('left_wheel_joint')
            iR = msg.name.index('right_wheel_joint')
            alphaL_dot = msg.velocity[iL]
            alphaR_dot = msg.velocity[iR]
            # Mantenemos omega_c de los motores porque es instantáneo (Feedforward sin latencia)
            self.omega_c = (self.R / self.d2) * (alphaR_dot - alphaL_dot)
        except (ValueError, IndexError):
            pass 

        try:
            iP = msg.name.index('top_base_joint')
            self.phi = msg.position[iP]
        except (ValueError, IndexError):
            pass

        self.control_step(dt)

    def nav_status_cb(self, msg):
        # Estados activos: 1 ACCEPTED, 2 EXECUTING, 3 CANCELING
        active = any(st.status in (1, 2, 3) for st in msg.status_list)
        if self.nav_active and not active:
            # Termino el goal: soltar objetivos y devolver el control al teleop
            self.theta_p_target = None
            self._hold_target = None
            self._phi_target = None
        self.nav_active = active

    def cmd_vel_cb(self, msg):
        """Guarda el yaw rate pedido para la plataforma (angular.z)."""
        self.theta_p_dot_cmd = msg.angular.z if self.follow_cmd_vel else 0.0
        self._last_cmd_time = self.get_clock().now()

    def goal_pose_cb(self, msg):
        """
        Recibe el objetivo y ADAPTA el marco global.
        Si la flecha de RViz fue puesta en el mapa, usaremos el frame 'map'.
        """
        if self.yield_to_nav:
            # La orientacion final del goal la resuelve Nav2 (RotateToGoal)
            return
        self.global_frame = msg.header.frame_id
        
        q = msg.pose.orientation
        self.theta_p_target = 2.0 * math.atan2(q.z, q.w)
        self._phi_target = None
        self._goal_time = self.get_clock().now()
        
        self.get_logger().info(
            f"Nuevo theta_p objetivo en frame '{self.global_frame}': "
            f"{math.degrees(self.theta_p_target):.1f} grados"
        )

    # ----------------------------------------------------------
    #                   LAZO DE CONTROL
    # ----------------------------------------------------------
    def _fresh_cmd(self):
        """angular.z de /cmd_vel solo si es reciente; si no, 0."""
        if self.cmd_vel_timeout <= 0.0:
            return self.theta_p_dot_cmd
        if self._last_cmd_time is None:
            return 0.0
        age = (self.get_clock().now() - self._last_cmd_time).nanoseconds * 1e-9
        return self.theta_p_dot_cmd if age <= self.cmd_vel_timeout else 0.0

    def _hold_phi_step(self):
        """Mantiene phi. El teleop (angular.z) lo mueve; Nav2 sin goal no lo mueve."""
        ff = 0.0 if self.nav_active else (self._fresh_cmd() if self.follow_cmd_vel else 0.0)
        if self._phi_target is None:
            self._phi_target = self.phi
        if abs(ff) > 1e-3:
            self._phi_target = self.phi      # obedece al mando; al soltar guarda el phi actual
            cmd = ff
        else:
            err = self._phi_target - self.phi
            cmd = 0.0 if abs(err) < self.phi_deadband else self.Kp_phi * err
            cmd = max(-self.hold_max_phi_dot, min(self.hold_max_phi_dot, cmd))
        cmd = max(-self.max_phi_dot, min(self.max_phi_dot, cmd))
        msg = Float64MultiArray()
        msg.data = [float(cmd)]
        self.pub_platform.publish(msg)

    def wb_active_cb(self, msg):
        self.wb_active = msg.data

    def control_step(self, dt):
        """
        Usa TF2 para conocer la rotacion exacta del chasis en el mundo real.
        """
        if dt <= 0.0:
            return
        if self.wb_active:
            # Manda J_ext: soltar estado; al terminar se mantiene el phi en que quedo
            self._phi_target = None
            self._hold_target = None
            return
        if self.nav_gated and not self.nav_active:
            return
        if self.yield_to_nav and self.nav_active:
            # Nav2 manda: soltar estado para retomar limpio al terminar
            self._phi_target = None
            self._hold_target = None
            return
        # Objetivo huerfano: llego un goal_pose pero Nav2 no lo tiene activo (rechazado,
        # abortado muy rapido, etc.). Se suelta tras goal_stale_s para volver a mantener phi.
        if (self.hold_phi and self.theta_p_target is not None and not self.nav_active
                and self._goal_time is not None
                and (self.get_clock().now() - self._goal_time).nanoseconds * 1e-9 > self.goal_stale_s):
            self.theta_p_target = None
            self._phi_target = None
            self.get_logger().info("goal_pose sin goal activo en Nav2: se suelta el objetivo y se mantiene phi.")
        if self.hold_phi and self.theta_p_target is None:
            self._hold_phi_step()
            return

        # 1. PREGUNTAR A TF2 DÓNDE ESTAMOS REALMENTE
        try:
            # time=0 significa "dame el dato más reciente"
            trans = self.tf_buffer.lookup_transform(
                self.global_frame, 
                self.base_frame, 
                rclpy.time.Time()
            )
            q = trans.transform.rotation
            self.theta_c = 2.0 * math.atan2(q.z, q.w)
        except (LookupException, ConnectivityException, ExtrapolationException):
            # Si TF2 falla (ej. todavía no inicia el mapa), abortar este ciclo
            # pero mantener cancelación de giro si es posible.
            if self.theta_p_target is None:
                msg = Float64MultiArray()
                msg.data = [float(-self.omega_c)]
                self.pub_platform.publish(msg)
            return

        # 2. CALCULAR ORIENTACIÓN ABSOLUTA (Exacta)
        theta_p = self.theta_c + self.phi

        # 3. CONTROL
        if self.theta_p_target is None and not self.hold_when_no_goal:
            # Comportamiento anterior: solo cancela el giro del chasis (sin realimentacion)
            phi_dot_cmd = -self.omega_c
        else:
            if self.theta_p_target is not None:
                # Modo objetivo (goal_pose): igual que antes
                target = self.theta_p_target
                ff = 0.0
            else:
                # Modo mantener: captura la orientacion actual y la sostiene.
                # El angular.z de /cmd_vel desplaza ese objetivo (teleop q/e).
                if self._hold_target is None:
                    self._hold_target = theta_p
                ff = self._fresh_cmd()
                self._hold_target = wrap_to_pi(self._hold_target + ff * dt)
                target = self._hold_target

            error = wrap_to_pi(target - theta_p)

            # Log para terminal secundaria
            self._log_timer += dt
            if self._log_timer >= 1.0:
                debug_msg = (
                    f"Frame: {self.global_frame} | "
                    f"{'GOAL' if self.theta_p_target is not None else 'HOLD'} "
                    f"TARGET: {math.degrees(target):.1f} | "
                    f"ACTUAL: {math.degrees(theta_p):.1f} | "
                    f"ERROR: {math.degrees(error):.1f}"
                )
                msg_str = String()
                msg_str.data = debug_msg
                self.pub_debug.publish(msg_str)
                self._log_timer = 0.0

            # phi_dot = theta_p_dot_deseado - omega_c, con correccion proporcional
            phi_dot_cmd = (ff
                           + self.Kp_theta_p * error
                           - self.omega_c)
            phi_dot_cmd = max(-self.max_phi_dot, min(self.max_phi_dot, phi_dot_cmd))

        # 4. ENVIAR COMANDO AL MOTOR
        msg = Float64MultiArray()
        msg.data = [float(phi_dot_cmd)]
        self.pub_platform.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = PlatformOrientationController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()