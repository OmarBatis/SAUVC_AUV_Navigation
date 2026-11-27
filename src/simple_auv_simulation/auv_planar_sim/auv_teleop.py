#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import sys, select, termios, tty

msg = """
AUV 6-DOF Teleop Keyboard Controller
---------------------------
Translation:
   w : surge +x
   s : surge -x
   a : sway  +y
   d : sway  -y
   q : heave +z (up)
   e : heave -z (down)

Rotation:
   u : roll  +x
   o : roll  -x
   i : pitch +y
   k : pitch -y
   j : yaw   +z (left)
   l : yaw   -z (right)

Stop Commands:
   space : stop ALL
   x     : stop translation (linear)
   v     : stop rotation (angular)

CTRL-C to quit
"""

moveBindings = {
    'w': (1.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    's': (-1.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    'a': (0.0, 1.0, 0.0, 0.0, 0.0, 0.0),
    'd': (0.0, -1.0, 0.0, 0.0, 0.0, 0.0),
    'q': (0.0, 0.0, 1.0, 0.0, 0.0, 0.0),
    'e': (0.0, 0.0, -1.0, 0.0, 0.0, 0.0),
    'u': (0.0, 0.0, 0.0, 1.0, 0.0, 0.0),
    'o': (0.0, 0.0, 0.0, -1.0, 0.0, 0.0),
    'i': (0.0, 0.0, 0.0, 0.0, 1.0, 0.0),
    'k': (0.0, 0.0, 0.0, 0.0, -1.0, 0.0),
    'j': (0.0, 0.0, 0.0, 0.0, 0.0, 1.0),
    'l': (0.0, 0.0, 0.0, 0.0, 0.0, -1.0),
}


class AUVTeleop(Node):
    def __init__(self):
        super().__init__('auv_teleop')
        self.declare_parameter('speed', 0.2)
        self.declare_parameter('turn', 0.2)
        self.speed = self.get_parameter('speed').value
        self.turn = self.get_parameter('turn').value
        
        self.publisher_ = self.create_publisher(Twist, 'cmd_vel', 10)
        
        # State
        self.x, self.y, self.z = 0.0, 0.0, 0.0
        self.rx, self.ry, self.rz = 0.0, 0.0, 0.0

    def publish_twist(self):
        t = Twist()
        t.linear.x  = float(self.x * self.speed)
        t.linear.y  = float(self.y * self.speed)
        t.linear.z  = float(self.z * self.speed)
        t.angular.x = float(self.rx * self.turn)
        t.angular.y = float(self.ry * self.turn)
        t.angular.z = float(self.rz * self.turn)
        self.publisher_.publish(t)

    def stop_all(self):
        self.x, self.y, self.z = 0.0, 0.0, 0.0
        self.rx, self.ry, self.rz = 0.0, 0.0, 0.0
        self.publish_twist()

    def stop_linear(self):
        self.x, self.y, self.z = 0.0, 0.0, 0.0
        self.publish_twist()

    def stop_angular(self):
        self.rx, self.ry, self.rz = 0.0, 0.0, 0.0
        self.publish_twist()


def getKey(settings, timeout):
    tty.setraw(sys.stdin.fileno())
    rlist, _, _ = select.select([sys.stdin], [], [], timeout)
    if rlist:
        key = sys.stdin.read(1)
    else:
        key = ''
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key


def main():
    rclpy.init()
    settings = termios.tcgetattr(sys.stdin)
    node = AUVTeleop()

    print(msg)
    
    try:
        while rclpy.ok():
            key = getKey(settings, 0.1)
            if key != '':
                if key in moveBindings.keys():
                    ax, ay, az, arx, ary, arz = moveBindings[key]
                    if any([ax, ay, az]):
                        node.x, node.y, node.z = ax, ay, az
                    if any([arx, ary, arz]):
                        node.rx, node.ry, node.rz = arx, ary, arz
                    node.publish_twist()
                    print(f"\rCmd > linear:[{node.x:.1f}, {node.y:.1f}, {node.z:.1f}] angular:[{node.rx:.1f}, {node.ry:.1f}, {node.rz:.1f}]   ", end="")
                elif key == ' ':  # stop all
                    node.stop_all()
                    print("\rCmd > STOP ALL                                       ", end="")
                elif key == 'x':  # stop linear
                    node.stop_linear()
                    print("\rCmd > STOP LINEAR                                    ", end="")
                elif key == 'v':  # stop angular
                    node.stop_angular()
                    print("\rCmd > STOP ANGULAR                                   ", end="")
                elif key == '\x03':  # CTRL-C
                    break
            
            rclpy.spin_once(node, timeout_sec=0)

    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f"\nTeleop error: {e}")
    finally:
        node.stop_all()
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
