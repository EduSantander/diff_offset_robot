#!/usr/bin/env python3
import sys
import termios
import tty
import select
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from action_msgs.msg import GoalStatusArray
from rclpy.signals import SignalHandlerOptions

# --- CONFIGURACIÓN DE TECLAS ---
# w/x: Velocidad en X (Adelante/Atrás)
# a/d: Velocidad en Y (Izquierda/Derecha)
# q/e: Rotación de la Base Superior (Angular Z)
# z: Detiene solo la rotacion de la base superior (mantiene su phi)
# s/ESPACIO: Parada de emergencia

msg = """
---------------------------------------
CONTROL DE ROBOT DIFF-OFFSET + TORRETA
---------------------------------------
Mover el Chasis:
   q    w    e
   a    s    d
        x

w/x : Aumentar/Disminuir velocidad X (Adelante/Atrás)
a/d : Aumentar/Disminuir velocidad Y (Lateral)
q/e : Girar Base Superior (Izquierda/Derecha)
z   : Detener solo la rotacion de la base superior

ESPACIO o 's' : PARADA FORZADA

CTRL-C para salir
"""

# Ajustes de velocidad máximos y pasos de incremento
MAX_LIN_VEL = 0.5
MAX_ANG_VEL = 1.0
MAX_LAT_VEL = 0.15
LIN_STEP_SIZE = 0.05
ANG_STEP_SIZE = 0.1

class CustomTeleop(Node):
    def __init__(self):
        super().__init__('custom_teleop_node')
        
        # Publicamos en /cmd_vel_teleop (Nav2 usa /cmd_vel). kinematics_node
        # elige: con goal de Nav2 activo usa Nav2, sin goal usa el teleop.
        topic = self.declare_parameter('cmd_vel_topic', '/cmd_vel_teleop').value
        self.publisher_ = self.create_publisher(Twist, topic, 10)
        self.nav_active = False
        self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status',
                                 self.nav_status_cb, 10)

        # Estado actual de velocidades
        self.target_vx = 0.0
        self.target_vy = 0.0
        self.target_ang_z = 0.0 # Esto controla tu base superior
        
        self.settings = termios.tcgetattr(sys.stdin)

    def nav_status_cb(self, msg):
        active = any(st.status in (1, 2, 3) for st in msg.status_list)
        if active and not self.nav_active:
            # Empieza un goal: poner el teleop en cero para que al terminar
            # el robot NO retome la velocidad que tenia guardada.
            self.target_vx = 0.0
            self.target_vy = 0.0
            self.target_ang_z = 0.0
            print("\n[Nav2] Goal activo: teleop en pausa y en cero.")
        elif self.nav_active and not active:
            print("\n[Nav2] Goal terminado: teleop activo.")
        self.nav_active = active

    def get_key(self):
        tty.setraw(sys.stdin.fileno())
        rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
        if rlist:
            key = sys.stdin.read(1)
        else:
            key = ''
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        return key

    def print_state(self):
        print(f"\rVel X: {self.target_vx:.2f} | Vel Y: {self.target_vy:.2f} | Base Z: {self.target_ang_z:.2f}   ", end="")

    def run(self):
        print(msg)
        try:
            while rclpy.ok():
                key = self.get_key()
                # Procesar callbacks (estado de Nav2) sin bloquear
                rclpy.spin_once(self, timeout_sec=0.0)
                
                # --- Lógica de Control ---
                
                # Eje X (Adelante / Atrás)
                if key == 'w':
                    self.target_vx = min(self.target_vx + LIN_STEP_SIZE, MAX_LIN_VEL)
                elif key == 'x':
                    self.target_vx = max(self.target_vx - LIN_STEP_SIZE, -MAX_LIN_VEL)
                
                # Eje Y (Izquierda / Derecha - Tu cinemática lo permite)
                elif key == 'a':
                    self.target_vy = min(self.target_vy + LIN_STEP_SIZE, MAX_LAT_VEL)
                elif key == 'd':
                    self.target_vy = max(self.target_vy - LIN_STEP_SIZE, -MAX_LAT_VEL)
                
                # Eje Z (Rotación de la Base Superior)
                elif key == 'q':
                    self.target_ang_z = min(self.target_ang_z + ANG_STEP_SIZE, MAX_ANG_VEL)
                elif key == 'e':
                    self.target_ang_z = max(self.target_ang_z - ANG_STEP_SIZE, -MAX_ANG_VEL)
                
                # Detener solo la rotacion de la base superior
                elif key == 'z':
                    self.target_ang_z = 0.0

                # Parada (Stop)
                elif key == 's' or key == ' ':
                    self.target_vx = 0.0
                    self.target_vy = 0.0
                    self.target_ang_z = 0.0
                    print("\n¡PARADA!")

                # Salir
                elif key == '\x03': # Ctrl+C
                    break

                # Publicar mensaje
                twist = Twist()
                twist.linear.x = float(self.target_vx)
                twist.linear.y = float(self.target_vy)
                twist.angular.z = float(self.target_ang_z)
                
                self.publisher_.publish(twist)
                self.print_state()

        except KeyboardInterrupt:
            pass
        except Exception as e:
            print(e)

        finally:
            # Al salir, enviar la parada (varias veces por si se pierde alguna)
            stop = Twist()
            for _ in range(3):
                try:
                    self.publisher_.publish(stop)
                except Exception:
                    break
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)

def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = CustomTeleop()
    node.run()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()