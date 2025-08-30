
# Minimal unicycle trajectory generator for DWA
import numpy as np

class TrajectoryGenerator:
    def __init__(self, config=None):
        self.config = config if config is not None else {}

    def generate(self, robot_state, v_cmd, w_cmd, config=None):
        cfg = config if config is not None else self.config
        x, y, theta = robot_state['x'], robot_state['y'], robot_state['theta']
        v = robot_state.get('vx', 0.0)
        w = robot_state.get('vtheta', 0.0)
        dt = cfg.get('dt', 0.1)
        predict_time = cfg.get('predict_time', 2.0)
        acc_lin = cfg.get('acc_lin', 0.5)
        acc_rot = cfg.get('acc_rot', 1.0)
        steps = int(round(predict_time / dt))
        traj = [{'x': x, 'y': y, 'theta': theta, 'v': v, 'w': w, 't': 0.0}]
        for i in range(1, steps+1):
            # Simple velocity ramping
            v = min(v + acc_lin * dt, v_cmd) if v < v_cmd else max(v - acc_lin * dt, v_cmd)
            w = min(w + acc_rot * dt, w_cmd) if w < w_cmd else max(w - acc_rot * dt, w_cmd)
            x += v * np.cos(theta) * dt
            y += v * np.sin(theta) * dt
            theta += w * dt
            theta = (theta + np.pi) % (2 * np.pi) - np.pi
            traj.append({'x': x, 'y': y, 'theta': theta, 'v': v, 'w': w, 't': i * dt})
        return traj, {}
