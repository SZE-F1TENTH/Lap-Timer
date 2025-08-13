import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
import math
import time
import sys
 
class ProximityTimerNode(Node):
    def __init__(self):
        super().__init__('proximity_timer_node')
 
        # Paraméterek
        # self.target_position = (0, 0) # (-4.41, 13.92) # Általad megadott célkoordináták (x, y) (0.087, -13.19)
        self.enter_radius = 0.80  # 10 cm
        self.exit_radius = 0.80  # 25 cm
 
        # Állapotváltozók
        self.inside_zone = False
        self.timer_started = False
        self.start_time = None
        
        # Sebesség statisztikák
        self.current_speed = 0.0
        self.min_speed = float('inf')
        self.max_speed = 0.0
        self.sum_speed = 0.0
        self.speed_count = 0
        self.lap_count = 0
        self.target_position = None  # will be set from first odometry
        self.enter_radius = 0.80
        self.exit_radius = 0.80
        self.target_initialized = False
        # Subscriber & Publisher
        self.speed_subscription = self.create_subscription(
            Odometry,
            '/ego_racecar/opp_odom',
            self.odom_cb,
            30)
        
        self.publisher_ = self.create_publisher(String, '/elapsed_time', 10)
        self.marker_pub = self.create_publisher(Marker, 'time_machine', 10)
        
        # Kezdő állapot kiírása
        self.clear_terminal_and_print("Várakozás körökre...")
 
        self.odom_history = []  # [(timestamp, x, y, vx)]
        self.odom_window_sec = 6.0
        self.vx_min = 0.0
        self.vx_max = 5.0
 
    def odom_cb(self, msg: Odometry):
        # speed calculation
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        self.current_speed = math.sqrt(vx**2 + vy**2)

        if self.timer_started:
            self.min_speed = min(self.min_speed, self.current_speed)
            self.max_speed = max(self.max_speed, self.current_speed)
            self.sum_speed += self.current_speed
            self.speed_count += 1

        # position
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        # Initialize target from first message
        if not self.target_initialized:
            self.target_position = (x, y)
            self.target_initialized = True
            self.clear_terminal_and_print(
                f"Kezdőpont rögzítve: ({self.target_position[0]:.2f}, {self.target_position[1]:.2f}). "
                f"Várakozás a zóna elhagyására az időmérés indításához..."
            )
            # Optionally publish a marker for the start point here
            # then return to wait for the next message
            return

        # ... your existing marker trail code ...

        dist = math.hypot(x - self.target_position[0], y - self.target_position[1])

        if dist < self.enter_radius:
            if not self.inside_zone:
                self.inside_zone = True
                if self.timer_started:
                    # stop timer, compute stats, publish, print...
                    elapsed = time.time() - self.start_time
                    avg_speed = self.sum_speed / self.speed_count if self.speed_count > 0 else 0
                    self.lap_count += 1

                    msg_out = String()
                    msg_out.data = f"ELLAPSED:{elapsed:.2f} AVG_S:{avg_speed:.2f} MIN_S:{self.min_speed:.2f} MAX_S:{self.max_speed:.2f} LAP_C:{self.lap_count}"
                    self.publisher_.publish(msg_out)

                    self.clear_terminal_and_print(
                        f"Kör #{self.lap_count}\n"
                        f"Idő: {elapsed:.2f} másodperc\n"
                        f"Átlagsebesség: {avg_speed:.2f} m/s\n"
                        f"Minimum sebesség: {self.min_speed:.2f} m/s\n"
                        f"Maximum sebesség: {self.max_speed:.2f} m/s\n"
                    )

                    self.timer_started = False
                    self.min_speed = float('inf')
                    self.max_speed = 0.0
                    self.sum_speed = 0.0
                    self.speed_count = 0

        elif dist > self.exit_radius:
            if self.inside_zone:
                self.inside_zone = False
                self.start_time = time.time()
                self.timer_started = True
                self.get_logger().debug("Kilépés a zónából – időmérés indul")

 
    def clear_terminal_and_print(self, text):
        # Kurzor mozgatása a terminál elejére és képernyő törlése
        sys.stdout.write("\033[H\033[J")  # Clear screen and move cursor to home position
        print(text)
        sys.stdout.flush()
 
def main(args=None):
    rclpy.init(args=args)
    node = ProximityTimerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
 
if __name__ == '__main__':
    main()
 
 
