import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
import numpy as np

from .dwa_planner import DWAPlanner
# from .trajectory import TrajectoryGenerator
# from .evaluator import TrajectoryEvaluator
# from .visualizer import Visualizer

class DWANode(Node):
    def goal_callback(self, msg):
        self.goal = [msg.pose.position.x, msg.pose.position.y]
        self.get_logger().info(f"New goal set: {self.goal}")
    def __init__(self):
        super().__init__('dwa_local_planner')
        # Declare all parameters with defaults (actual values loaded from dwa_params.yaml)
        self.declare_parameter('min_v', 0.0)
        self.declare_parameter('max_v', 0.22)
        self.declare_parameter('min_w', -2.84)
        self.declare_parameter('max_w', 2.84)
        self.declare_parameter('num_v_samples', 8)
        self.declare_parameter('num_w_samples', 8)
        self.declare_parameter('acc_lin', 0.5)
        self.declare_parameter('acc_rot', 1.0)
        self.declare_parameter('dt', 0.1)
        self.declare_parameter('goal_tolerance', 0.1)
        self.declare_parameter('orient_tolerance', 0.2)
        self.declare_parameter('stop_clearance', 0.2)
        self.declare_parameter('predict_time', 2.0)
        self.declare_parameter('hysteresis_alpha', 0.7)
        self.declare_parameter('log_level', 'INFO')
        self.declare_parameter('heading_weight', 1.0)
        self.declare_parameter('clearance_weight', 1.5)
        self.declare_parameter('smoothness_weight', 0.1)
        self.declare_parameter('velocity_weight', 0.2)
        self.declare_parameter('collision_penalty', 1000000.0)
        # Visualizer parameters
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('candidate_lifetime', 0.5)
        self.declare_parameter('best_lifetime', 0.0)
        self.declare_parameter('goal_lifetime', 0.0)
        self.declare_parameter('obstacle_radius', 0.08)
        self.declare_parameter('penalty_min', 0.0)
        self.declare_parameter('penalty_max', 100.0)
        self.declare_parameter('best_color', [1.0, 0.0, 0.0, 0.9])
        self.declare_parameter('goal_marker_size', 0.2)
        self.declare_parameter('goal_color', [0.0, 1.0, 0.0, 0.8])
        self.declare_parameter('obstacle_color', [0.2, 0.2, 0.2, 0.7])
        self.declare_parameter('planner_rate', 10.0)
        self.declare_parameter('goal_x', 1.0)
        self.declare_parameter('goal_y', 1.0)
        self.declare_parameter('footprint_color', [1.0, 0.7, 0.0, 0.8])

        # Helper for type-safe parameter loading
        def get_param(name, ptype=float):
            val = self.get_parameter(name).get_parameter_value()
            if ptype == float:
                return val.double_value
            if ptype == int:
                return int(val.double_value)
            if ptype == str:
                return val.string_value
            if ptype == list:
                return list(val.double_array_value)
            raise TypeError(f"Unsupported param type {ptype}")
        self.get_param = get_param

        # Build config dict with correct types (minimal, concise)
        param_types = {
            'min_v': float, 'max_v': float, 'min_w': float, 'max_w': float,
            'num_v_samples': int, 'num_w_samples': int, 'acc_lin': float, 'acc_rot': float, 'dt': float,
            'goal_tolerance': float, 'orient_tolerance': float, 'stop_clearance': float, 'predict_time': float,
            'hysteresis_alpha': float, 'log_level': str, 'heading_weight': float, 'clearance_weight': float,
            'smoothness_weight': float, 'velocity_weight': float, 'collision_penalty': float, 'frame_id': str,
            'candidate_lifetime': float, 'best_lifetime': float, 'goal_lifetime': float, 'obstacle_radius': float,
            'penalty_min': float, 'penalty_max': float, 'best_color': list, 'goal_marker_size': float,
            'goal_color': list, 'obstacle_color': list, 'footprint_color': list, 'planner_rate': float
        }
        self.config = {k: self.get_param(k, t) for k, t in param_types.items()}

        # Set log level
        import rclpy.logging
        log_level = self.config['log_level'].upper()
        rclpy.logging.set_logger_level(self.get_name(), getattr(rclpy.logging.LoggingSeverity, log_level, rclpy.logging.LoggingSeverity.INFO))

        # Goal handling
        self.goal = [self.get_param('goal_x', float), self.get_param('goal_y', float)]
        from geometry_msgs.msg import PoseStamped
        self.goal_sub = self.create_subscription(PoseStamped, '/goal_pose', self.goal_callback, 10)

        # Visualizer refactor: pass parent node
        from .visualizer import Visualizer
        self.visualizer = Visualizer(self)

        # Timer frequency parameterized
        self.timer = self.create_timer(1.0 / self.config['planner_rate'], self.timer_callback)

        # Initialize helpers
        from .trajectory import TrajectoryGenerator
        from .evaluator import TrajectoryEvaluator
        self.trajectory_generator = TrajectoryGenerator(self.config)
        self.evaluator = TrajectoryEvaluator(self.config)
        self.planner = DWAPlanner(self.config, self.trajectory_generator, self.evaluator, logger=self.get_logger())

        # Publishers
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # Subscribers
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)

        # State
        self.robot_state = None
        self.obstacles = None
        self.get_logger().info("DWA Node initialized.")

    # Remove duplicate __init__ and helper code (keep only one)

    def odom_callback(self, msg):
        # Extract robot state from Odometry
        pose = msg.pose.pose
        twist = msg.twist.twist
        orientation = pose.orientation
        # Convert quaternion to yaw
        yaw = self.quaternion_to_yaw(orientation)
        self.robot_state = {
            'x': pose.position.x,
            'y': pose.position.y,
            'theta': yaw,
            'vx': twist.linear.x,
            'vy': twist.linear.y,
            'vtheta': twist.angular.z
        }

    def scan_callback(self, msg):
        # Convert LaserScan to obstacle points (simple polar to cartesian)
        ranges = np.array(msg.ranges)
        angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment
        mask = np.isfinite(ranges)
        xs = ranges[mask] * np.cos(angles[mask])
        ys = ranges[mask] * np.sin(angles[mask])
        self.obstacles = np.stack([xs, ys], axis=-1).tolist()

    def timer_callback(self):
        if self.robot_state is None or self.obstacles is None or self.planner is None:
            return
        v, w, traj, breakdown, candidates = self.planner.plan(self.robot_state, self.goal, self.obstacles)
        # Log only the penalty value for clarity
        penalty = None
        if candidates and len(candidates) > 0:
            penalty = min([c['penalty'] for c in candidates])
        self.get_logger().info(f"[DWA] penalty: {penalty if penalty is not None else 'N/A'}")
        # Planner safety: stop if no valid trajectory
        if traj is None:
            self.get_logger().warn("No valid trajectory found. Stopping.")
            cmd = Twist()
            self.cmd_vel_pub.publish(cmd)
            return
        # Publish cmd_vel
        cmd = Twist()
        cmd.linear.x = float(v)
        cmd.angular.z = float(w)
        self.cmd_vel_pub.publish(cmd)
        # Goal reached message
        if breakdown and isinstance(breakdown, dict) and breakdown.get('reason') == 'goal_reached':
            self.get_logger().info("\033[1;32m[DWA] Goal reached successfully!\033[0m")
        # Publish visualization markers
        obstacles = self.obstacles if self.obstacles else None
        footprint = None  # Optionally set robot footprint polygon here
        self.visualizer.publish(candidates, best={'traj': traj} if traj else None, goal=self.goal, obstacles=obstacles, footprint=footprint)

    @staticmethod
    def quaternion_to_yaw(q):
        # Convert quaternion to yaw angle
        import math
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)


def main(args=None):
    rclpy.init(args=args)
    node = DWANode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
