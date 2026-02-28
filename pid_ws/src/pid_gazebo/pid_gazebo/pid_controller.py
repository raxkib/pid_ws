import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
import time

class PIDController(Node):

    def __init__(self):
        super().__init__('pid_controller')

        # ===== PID GAINS =====
        self.Kp = 5.0
        self.Ki = 0.0
        self.Kd = 0.5

        self.target = 1.0  # radians

        self.prev_error = 0.0
        self.integral = 0.0
        self.prev_time = time.time()

        self.position = 0.0

        self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_callback,
            10
        )

        self.publisher = self.create_publisher(
            Float64,
            '/arm_joint/command',
            10
        )

        self.create_timer(0.01, self.control_loop)  # 100 Hz

    def joint_callback(self, msg):
        if 'arm_joint' in msg.name:
            i = msg.name.index('arm_joint')
            self.position = msg.position[i]

    def control_loop(self):
        now = time.time()
        dt = now - self.prev_time
        self.prev_time = now

        error = self.target - self.position
        self.integral += error * dt
        derivative = (error - self.prev_error) / dt if dt > 0 else 0.0

        output = (
            self.Kp * error +
            self.Ki * self.integral +
            self.Kd * derivative
        )

        self.prev_error = error

        msg = Float64()
        msg.data = output
        self.publisher.publish(msg)

        self.get_logger().info(
            f"pos={self.position:.2f} error={error:.2f}"
        )

def main():
    rclpy.init()
    rclpy.spin(PIDController())
    rclpy.shutdown()

if __name__ == '__main__':
    main()
