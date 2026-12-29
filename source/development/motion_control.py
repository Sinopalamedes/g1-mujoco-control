"""Planar reference tracking using explicitly recorded MuJoCo state feedback."""
import math

import numpy as np

LIMITS = np.array([0.5, 0.3, 0.5])
THRESHOLDS = {'version': 'motion-quality/v1', 'zero_position_max_m': 0.15,
              'lateral_error_max_m': 0.20, 'yaw_error_max_rad': math.radians(5),
              'steady_velocity_error_max_m_s': 0.05, 'stop_window_s': 3.,
              'stop_mean_speed_max_m_s': 0.03, 'stop_displacement_max_m': 0.05,
              'stop_tilt_max_rad': 0.20, 'stop_deadline_s': 5.}


def yaw(quaternion):
    w, x, y, z = quaternion
    return math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))


def rotation(angle):
    return np.array([[math.cos(angle), -math.sin(angle)], [math.sin(angle), math.cos(angle)]])


class PlanarController:
    def __init__(self, position, quaternion, command):
        self.initial_position = np.asarray(position, dtype=float).copy()
        self.initial_yaw = yaw(quaternion)
        self.command = np.asarray(command, dtype=float).copy()
        self.stop_time = None
        self.ramp_s = 2.

    def request_stop(self, time_s):
        if self.stop_time is None:
            self.stop_time = float(time_s)

    def evaluate(self, time_s, position, quaternion):
        progress = time_s
        scale = 1.
        phase = 'tracking' if np.any(self.command) else 'holding'
        if self.stop_time is not None and time_s >= self.stop_time:
            elapsed = min(self.ramp_s, time_s - self.stop_time)
            progress = self.stop_time + elapsed - elapsed**2 / (2 * self.ramp_s)
            scale = 1 - elapsed / self.ramp_s
            phase = 'decelerating' if scale > 0 else 'holding'
        angle = self.command[2] * progress
        if abs(self.command[2]) < 1e-10:
            offset = self.command[:2] * progress
        else:
            omega = self.command[2]
            integral = np.array([[math.sin(angle), math.cos(angle)-1],
                                 [1-math.cos(angle), math.sin(angle)]]) / omega
            offset = integral @ self.command[:2]
        reference = self.initial_position + rotation(self.initial_yaw) @ offset
        reference_yaw = self.initial_yaw + angle
        position_error = reference - np.asarray(position)
        actual_yaw = yaw(quaternion)
        heading_error = math.atan2(math.sin(reference_yaw-actual_yaw), math.cos(reference_yaw-actual_yaw))
        task = self.command * scale
        world_velocity = rotation(reference_yaw) @ task[:2] + 0.5 * position_error
        policy_command = np.r_[rotation(actual_yaw).T @ world_velocity, task[2] + 1.5 * heading_error]
        limited = np.clip(policy_command, -LIMITS, LIMITS)
        return {'reference_position_world_m': reference.tolist(), 'reference_yaw_rad': float(reference_yaw),
                'reference_heading_initial_rad': self.initial_yaw, 'position_error_world_m': position_error.tolist(),
                'yaw_error_rad': heading_error, 'policy_command': limited.tolist(), 'task_command': task.tolist(),
                'task_requested_command': self.command.tolist(), 'motion_phase': phase,
                'command_limited': bool(np.any(limited != policy_command)), 'stop_requested_sim_s': self.stop_time}


def evaluate_quality(samples):
    result = {'thresholds': THRESHOLDS.copy(), 'passed': False, 'stop_verified': False}
    if not samples:
        result['reason'] = 'no physical samples'
        return result
    requested = np.asarray(samples[0]['task_requested_command'])
    errors = np.asarray([s['position_error_world_m'] for s in samples])
    initial_yaw = samples[0].get('reference_heading_initial_rad', 0.)
    lateral = errors @ np.array([-math.sin(initial_yaw), math.cos(initial_yaw)])
    stationary = np.linalg.norm(requested[:2]) < 1e-8
    maximum_position = float(np.linalg.norm(errors, axis=1).max())
    maximum_lateral = float(np.abs(lateral).max())
    maximum_yaw = max(abs(s['yaw_error_rad']) for s in samples)
    position_ok = maximum_position <= THRESHOLDS['zero_position_max_m'] if stationary else maximum_lateral <= THRESHOLDS['lateral_error_max_m']
    stop_time = next((s['stop_requested_sim_s'] for s in samples if s['stop_requested_sim_s'] is not None), None)
    steady = [s for s in samples if s['sim_time_s'] >= 5 and (stop_time is None or s['sim_time_s'] < stop_time)]
    steady_error = None
    if steady:
        mean_velocity = np.mean([s['base_linear_velocity_body_m_s'][:2] for s in steady], axis=0)
        steady_error = float(np.linalg.norm(mean_velocity-requested[:2]))

    def holding_window(index):
        end = samples[index]['sim_time_s']
        if end < stop_time + THRESHOLDS['stop_window_s']:
            return False
        window = [s for s in samples[:index+1] if s['sim_time_s'] >= end-THRESHOLDS['stop_window_s']-1e-8]
        if end-window[0]['sim_time_s'] < THRESHOLDS['stop_window_s']-0.021:
            return False
        mean_speed = np.linalg.norm(np.mean([s['base_linear_velocity_world_m_s'][:2] for s in window], axis=0))
        positions = np.asarray([s['base_position_m'][:2] for s in window])
        displacement = np.linalg.norm(positions-positions[0], axis=1).max()
        return (mean_speed <= THRESHOLDS['stop_mean_speed_max_m_s']
                and displacement <= THRESHOLDS['stop_displacement_max_m']
                and max(s['tilt_rad'] for s in window) <= THRESHOLDS['stop_tilt_max_rad'])

    first_hold = None
    if stop_time is not None:
        for i, sample in enumerate(samples):
            if holding_window(i):
                first_hold = sample['sim_time_s']
                break
        result['stop_verified'] = bool(first_hold is not None and first_hold-stop_time <= THRESHOLDS['stop_deadline_s']+1e-8 and holding_window(len(samples)-1))
    result.update(position_error_max_m=maximum_position, lateral_error_max_m=maximum_lateral,
                  yaw_error_max_rad=maximum_yaw, steady_mean_velocity_error_m_s=steady_error,
                  stop_requested_sim_s=stop_time, first_hold_verified_sim_s=first_hold)
    result['passed'] = bool(position_ok and maximum_yaw <= THRESHOLDS['yaw_error_max_rad']
                            and (steady_error is None or steady_error <= THRESHOLDS['steady_velocity_error_max_m_s'])
                            and (stop_time is None or result['stop_verified']))
    return result


def foot_contacts(model, data, feet):
    """Last solved-step forces and foot-body tangential speed proxy, world frame."""
    import mujoco
    floor = model.geom('floor').id
    result = {}
    for side, body in feet.items():
        velocity = np.zeros(6)
        mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, body, velocity, 0)
        normal = 0.
        count = 0
        for contact_index in range(data.ncon):
            contact = data.contact[contact_index]
            geoms = [int(contact.geom1), int(contact.geom2)]
            if floor not in geoms or body not in model.geom_bodyid[geoms]:
                continue
            force = np.zeros(6)
            mujoco.mj_contactForce(model, data, contact_index, force)
            normal += abs(float(force[0]))
            count += 1
        result[side] = {'contact_count': count, 'normal_force_n': normal,
                        'tangential_speed_proxy_m_s': float(np.linalg.norm(velocity[3:5])),
                        'in_contact': normal > 5., 'body_position_world_m': data.xpos[body].tolist()}
    return result
