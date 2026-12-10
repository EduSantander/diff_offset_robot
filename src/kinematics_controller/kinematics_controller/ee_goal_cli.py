#!/usr/bin/env python3
"""
Manda una pose objetivo del efector a whole_body_controller y muestra el avance.

  ros2 run kinematics_controller ee_goal X Y Z ROLL PITCH YAW      (m y grados, frame map)
  ros2 run kinematics_controller ee_goal --here                    (pose actual del efector)
  ros2 run kinematics_controller ee_goal --cancel

Ejemplo: efector a 1.2 m de altura, apuntando hacia abajo (eje z de tool0 hacia -z):
  ros2 run kinematics_controller ee_goal 1.5 0.5 1.2 180 0 0
"""
import math
import sys
import time
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Empty, String
from tf2_ros import Buffer, TransformListener


def quat_from_rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = (math.cos(r / 2), math.sin(r / 2), math.cos(p / 2),
                              math.sin(p / 2), math.cos(y / 2), math.sin(y / 2))
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def main():
    args = sys.argv[1:]
    rclpy.init()
    n = Node('ee_goal_cli')
    if args and args[0] == '--cancel':
        pub = n.create_publisher(Empty, '/ee_goal/cancel', 10)
        time.sleep(0.5)
        pub.publish(Empty())
        time.sleep(0.2)
        print('Cancelado.')
        rclpy.shutdown()
        return
    status = {'txt': ''}
    n.create_subscription(String, '/whole_body/status', lambda m: status.__setitem__('txt', m.data), 10)
    pub = n.create_publisher(PoseStamped, '/ee_goal', 10)
    g = PoseStamped()
    g.header.frame_id = 'map'
    if args and args[0] == '--here':
        tb = Buffer()
        TransformListener(tb, n)
        t0 = time.time()
        while time.time() - t0 < 5:
            rclpy.spin_once(n, timeout_sec=0.1)
            if tb.can_transform('map', 'ur10_tool0', Time()):
                break
        tr = tb.lookup_transform('map', 'ur10_tool0', Time()).transform
        g.pose.position.x, g.pose.position.y, g.pose.position.z = tr.translation.x, tr.translation.y, tr.translation.z
        g.pose.orientation = tr.rotation
    elif len(args) == 6:
        x, y, z, r, p, yw = map(float, args)
        g.pose.position.x, g.pose.position.y, g.pose.position.z = x, y, z
        qx, qy, qz, qw = quat_from_rpy(*(math.radians(a) for a in (r, p, yw)))
        g.pose.orientation.x, g.pose.orientation.y, g.pose.orientation.z, g.pose.orientation.w = qx, qy, qz, qw
    else:
        print(__doc__)
        rclpy.shutdown()
        return
    t0 = time.time()
    while pub.get_subscription_count() == 0 and time.time() - t0 < 5:
        rclpy.spin_once(n, timeout_sec=0.1)
    pub.publish(g)
    p = g.pose.position
    print(f'Objetivo enviado: ({p.x:.3f}, {p.y:.3f}, {p.z:.3f}) en map. Ctrl-C para dejar de mirar '
          f'(el robot sigue); "ee_goal --cancel" para detenerlo.')
    last, seen_busy = '', False
    try:
        while rclpy.ok():
            rclpy.spin_once(n, timeout_sec=0.2)
            txt = status['txt']
            if txt and txt != last:
                print(' ', txt)
                last = txt
            if txt and not txt.startswith(('IDLE', 'HOLD')):
                seen_busy = True
            if seen_busy and txt.startswith(('IDLE', 'HOLD')):
                if txt.startswith('HOLD'):
                    print('  (el robot mantiene la pose; se suelta con el teleop, otro objetivo o --cancel)')
                break
    except KeyboardInterrupt:
        pass
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
