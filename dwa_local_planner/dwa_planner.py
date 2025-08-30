
# Simple, clear DWA planner: samples velocities, simulates, evaluates, and selects best
import numpy as np
import logging

class DWAPlanner:
	def __init__(self, config, trajectory_generator, evaluator, logger=None):
		self.config = config
		self.trajectory_generator = trajectory_generator
		self.evaluator = evaluator
		self.logger = logger or logging.getLogger("DWAPlanner")
		self.prev_v = 0.0
		self.prev_w = 0.0

	def plan(self, robot_state, goal, obstacles):
		# Stop if at goal
		dx, dy = goal[0] - robot_state['x'], goal[1] - robot_state['y']
		dist = np.hypot(dx, dy)
		goal_theta = np.arctan2(dy, dx)
		dtheta = abs((robot_state['theta'] - goal_theta + np.pi) % (2 * np.pi) - np.pi)
		if dist < self.config.get('goal_tolerance', 0.1) and dtheta < self.config.get('orient_tolerance', 0.2):
			self.prev_v, self.prev_w = 0.0, 0.0
			return 0.0, 0.0, [], {'reason': 'goal_reached'}, []

		# Dynamic window
		dt = self.config.get('dt', 0.1)
		acc_lin = self.config.get('acc_lin', 0.5)
		acc_rot = self.config.get('acc_rot', 1.0)
		v_min = max(self.config['min_v'], robot_state['vx'] - acc_lin * dt)
		v_max = min(self.config['max_v'], robot_state['vx'] + acc_lin * dt)
		w_min = max(self.config['min_w'], robot_state['vtheta'] - acc_rot * dt)
		w_max = min(self.config['max_w'], robot_state['vtheta'] + acc_rot * dt)
		v_samples = np.linspace(v_min, v_max, self.config['num_v_samples'])
		w_samples = np.linspace(w_min, w_max, self.config['num_w_samples'])
		if 0.0 not in v_samples:
			v_samples = np.unique(np.append(v_samples, 0.0))
		if 0.0 not in w_samples:
			w_samples = np.unique(np.append(w_samples, 0.0))

		candidates = []
		for v in v_samples:
			for w in w_samples:
				traj, _ = self.trajectory_generator.generate(robot_state, v, w, self.config)
				penalty, breakdown = self.evaluator.evaluate(traj, goal, obstacles, self.config)
				if penalty >= self.config.get('collision_penalty', 1e6):
					continue
				candidates.append({'v': v, 'w': w, 'traj': traj, 'penalty': penalty, 'breakdown': breakdown})

		if not candidates:
			self.prev_v, self.prev_w = 0.0, 0.0
			return 0.0, 0.0, None, {'reason': 'no_valid_traj'}, []

		best = min(candidates, key=lambda x: (x['penalty'], -x['v'], abs(x['w'])))
		alpha = self.config.get('hysteresis_alpha', 0.7)
		v_cmd = alpha * self.prev_v + (1-alpha) * best['v']
		w_cmd = alpha * self.prev_w + (1-alpha) * best['w']
		self.prev_v, self.prev_w = v_cmd, w_cmd
		return v_cmd, w_cmd, best['traj'], best['breakdown'], candidates
