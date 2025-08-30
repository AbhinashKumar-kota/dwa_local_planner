
# Minimal DWA trajectory evaluator: heading, clearance, smoothness only
import math

class TrajectoryEvaluator:
    def __init__(self, config):
        self.config = config

    def evaluate(self, traj, goal, obstacles, config=None):
        cfg = config if config is not None else self.config
        heading_weight = cfg.get('heading_weight', 1.0)
        clearance_weight = cfg.get('clearance_weight', 1.5)
        smoothness_weight = cfg.get('smoothness_weight', 0.1)
        safe_distance = cfg.get('safe_distance', 0.2)
        collision_penalty = cfg.get('collision_penalty', 1e6)

        if not traj:
            return float('inf'), {'error': 'empty_trajectory'}

        final = traj[-1]
        heading_cost = math.hypot(goal[0] - final['x'], goal[1] - final['y'])

        min_clearance = float('inf')
        if obstacles:
            for point in traj:
                for ox, oy in obstacles:
                    dist = math.hypot(point['x'] - ox, point['y'] - oy)
                    if dist < min_clearance:
                        min_clearance = dist
        else:
            min_clearance = 10.0

        if min_clearance < safe_distance:
            return collision_penalty, {'heading': heading_cost, 'clearance': min_clearance, 'smoothness': 0, 'collision': True}
        clearance_cost = 1.0 / max(min_clearance, 0.1)
        smoothness_cost = sum(abs(point['w']) for point in traj) / len(traj)

        penalty = (heading_weight * heading_cost +
                   clearance_weight * clearance_cost +
                   smoothness_weight * smoothness_cost)
        breakdown = {'heading': heading_cost, 'clearance': min_clearance, 'smoothness': smoothness_cost, 'collision': False}
        return penalty, breakdown
