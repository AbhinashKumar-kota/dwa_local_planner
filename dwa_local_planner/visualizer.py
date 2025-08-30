from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point
from builtin_interfaces.msg import Duration

class Visualizer:
    def __init__(self, node):
        self.node = node
        self.best_pub = self.node.create_publisher(Marker, '/dwa/best_traj', 1)
        self.goal_pub = self.node.create_publisher(Marker, '/dwa/goal', 1)
        self.candidates_pub = self.node.create_publisher(MarkerArray, '/dwa/candidate_trajs', 1)
        self.obstacles_pub = self.node.create_publisher(Marker, '/dwa/obstacles', 1)

    def make_line_marker(self, traj, color, ns="best", marker_id=0):
        marker = Marker()
        marker.header.frame_id = self.node.get_parameter('frame_id').get_parameter_value().string_value
        marker.header.stamp = self.node.get_clock().now().to_msg()
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.scale.x = 0.03  # Default thickness
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
        marker.id = marker_id
        marker.ns = ns
        marker.points = [Point(x=s['x'], y=s['y'], z=0.0) for s in traj]
        marker.lifetime = Duration(sec=1, nanosec=0)
        return marker

    def make_goal_marker(self, goal, marker_id=0):
        marker = Marker()
        marker.header.frame_id = self.node.get_parameter('frame_id').get_parameter_value().string_value
        marker.header.stamp = self.node.get_clock().now().to_msg()
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.scale.x = marker.scale.y = marker.scale.z = 0.2
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = (0.0, 1.0, 0.0, 0.8)
        marker.pose.position.x = goal[0]
        marker.pose.position.y = goal[1]
        marker.pose.position.z = 0.0
        marker.id = marker_id
        marker.ns = "goal"
        marker.lifetime = Duration(sec=1, nanosec=0)
        return marker

    def publish(self, candidates, best, goal, obstacles=None, footprint=None):
        # Only publish best trajectory and goal
        if best and 'traj' in best:
            color = (1.0, 0.0, 0.0, 0.9)
            marker = self.make_line_marker(best['traj'], color)
            self.best_pub.publish(marker)
        if goal:
            marker = self.make_goal_marker(goal)
            self.goal_pub.publish(marker)

        # Candidate trajectories visualization
        penalty_max = self.node.get_parameter('penalty_max').get_parameter_value().double_value
        penalty_min = self.node.get_parameter('penalty_min').get_parameter_value().double_value if self.node.has_parameter('penalty_min') else 0.0
        candidate_lifetime = self.node.get_parameter('candidate_lifetime').get_parameter_value().double_value if self.node.has_parameter('candidate_lifetime') else 1.0
        marker_array = MarkerArray()
        for idx, cand in enumerate(candidates):
            traj = cand.get('traj', [])
            if not traj:
                continue
            penalty = cand.get('penalty', None)
            if penalty is not None:
                # Map penalty to color: green (low) to red (high)
                p = (penalty - penalty_min) / max(penalty_max - penalty_min, 1e-6)
                p = min(max(p, 0.0), 1.0)
                color = (1.0 - p, p, 0.2, 0.5)  # green to red
            else:
                color = (0.5, 0.5, 1.0, 0.3)  # fallback: light blue
            marker = self.make_line_marker(traj, ns="candidates", color=color, marker_id=idx)
            marker.lifetime = Duration(sec=int(candidate_lifetime), nanosec=int((candidate_lifetime % 1) * 1e9))
            marker_array.markers.append(marker)
        self.candidates_pub.publish(marker_array)
        self.node.get_logger().debug(f"Published {len(marker_array.markers)} candidate trajectories")

        # Best trajectory
        if best and best.get('traj'):
            best_color = self.node.get_parameter('best_color').get_parameter_value().double_array_value
            color = tuple(best_color) if len(best_color) == 4 else (1.0, 0.0, 0.0, 0.9)
            best_lifetime = self.node.get_parameter('best_lifetime').get_parameter_value().double_value
            marker = self.make_line_marker(best['traj'], ns="best", color=color, marker_id=999)
            marker.lifetime = Duration(sec=int(best_lifetime), nanosec=int((best_lifetime % 1) * 1e9))
            self.best_pub.publish(marker)
            self.node.get_logger().info("Best trajectory marker published")

        # Goal marker
        if goal:
            marker = self.make_goal_marker(goal, marker_id=0)
            self.goal_pub.publish(marker)
            self.node.get_logger().info("Goal marker published")

        # Optional: publish obstacles as SPHERE_LIST
        if obstacles:
            obs_marker = Marker()
            obs_marker.header.frame_id = self.node.get_parameter('frame_id').get_parameter_value().string_value
            obs_marker.header.stamp = self.node.get_clock().now().to_msg()
            obs_marker.type = Marker.SPHERE_LIST
            obs_marker.action = Marker.ADD
            radius = self.node.get_parameter('obstacle_radius').get_parameter_value().double_value
            color = self.node.get_parameter('obstacle_color').get_parameter_value().double_array_value
            obs_marker.scale.x = obs_marker.scale.y = obs_marker.scale.z = radius
            obs_marker.color.r, obs_marker.color.g, obs_marker.color.b, obs_marker.color.a = tuple(color) if len(color) == 4 else (0.2, 0.2, 0.2, 0.7)
            obs_marker.id = 101
            obs_marker.ns = "obstacles"
            obs_marker.lifetime = Duration(sec=0, nanosec=0)
            obs_marker.points = [Point(x=pt[0], y=pt[1], z=0.0) for pt in obstacles]
            self.obstacles_pub.publish(obs_marker)
            self.node.get_logger().debug(f"Published {len(obs_marker.points)} obstacle markers")

        # Optional: publish robot footprint as LINE_STRIP
        if footprint:
            fp_marker = Marker()
            fp_marker.header.frame_id = self.node.get_parameter('frame_id').get_parameter_value().string_value
            fp_marker.header.stamp = self.node.get_clock().now().to_msg()
            fp_marker.type = Marker.LINE_STRIP
            fp_marker.action = Marker.ADD
            fp_marker.scale.x = 0.03
            color = self.node.get_parameter('footprint_color').get_parameter_value().double_array_value
            fp_marker.color.r, fp_marker.color.g, fp_marker.color.b, fp_marker.color.a = tuple(color) if len(color) == 4 else (1.0, 0.7, 0.0, 0.8)
            fp_marker.id = 102
            fp_marker.ns = "footprint"
            fp_marker.lifetime = Duration(sec=0, nanosec=0)
            fp_marker.points = [Point(x=pt[0], y=pt[1], z=0.0) for pt in footprint]
            # Ensure closure for polygon
            if len(fp_marker.points) > 2:
                fp_marker.points.append(fp_marker.points[0])
            self.footprint_pub.publish(fp_marker)
            self.node.get_logger().debug(f"Published footprint marker with {len(fp_marker.points)} points")

# Optional: add methods for robot footprint, obstacles, text markers as needed
