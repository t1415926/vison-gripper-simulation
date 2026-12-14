"""Versioned standalone waypoint validation; never changes collection acceptance.

No transport gate. Count only consecutive qualified time intervals (first qualified
sample contributes zero). Truth is restricted to acceptance and post-grasp hold.
"""
import math

HOLD_PROTOCOL = 'unassisted-hold-0.4s-stationary-v1'


def contact_ready(evaluation):
    e = evaluation['physical_contact']
    return bool(evaluation['target_contact'] and e['bilateral'] and e['closed']
                and not e['unsafe_collision'] and not evaluation['wrong_targets']
                and not evaluation['failure_reason'])


class HoldOnlyAcceptance:
    def __init__(self):
        self.start = None
        self.last_time = None
        self.duration = 0.
        self.previous_qualified = False

    def update(self, evaluation, sim_time):
        if not math.isfinite(sim_time) or (self.last_time is not None and sim_time <= self.last_time):
            raise ValueError('Hold acceptance requires strictly increasing finite simulation times')
        c = evaluation['thresholds']; e = evaluation['physical_contact']
        if c['gravity_assistance'] or evaluation['acceptance_mode'] != 'fully_unassisted':
            raise ValueError('Hold-only protocol requires fully unassisted source evaluation')
        # Independent check of physical evidence, including actual applied wrench.
        wrench = evaluation['actual_external_wrench']
        if len(wrench) != 6:
            raise ValueError('Expected six actual external wrench components')
        force = math.sqrt(sum(float(x)**2 for x in wrench[:3]))
        torque = math.sqrt(sum(float(x)**2 for x in wrench[3:]))
        qualified = bool(contact_ready(evaluation) and evaluation['assistance_removed']
             and force <= c['assistance_force_tolerance_n']
             and torque <= c['assistance_torque_tolerance_nm']
             and e['relative_speed_mps'] < c['relative_speed_mps']
             and e['relative_drift_m'] < c['relative_position_m']
             and e['relative_angle_rad'] < c['relative_angle_rad'])
        if qualified:
            if not self.previous_qualified:
                self.start = sim_time
            self.duration = sim_time - self.start
        else:
            self.start = None
            self.duration = 0.
        slipped = self.previous_qualified and not qualified
        self.previous_qualified = qualified
        self.last_time = sim_time
        thresholds = dict(c, evaluation_hold_s=.4)
        thresholds.pop('transport_distance_m', None)
        return dict(evaluation, source_evaluator_success=evaluation['custom_success'],
                    source_evaluator_hold_s=evaluation['unassisted_hold_s'],
                    custom_success=bool(qualified and self.duration + 1e-9 >= .4),
                    unassisted_hold_s=self.duration, hold_qualified=qualified,
                    slipped=slipped, thresholds=thresholds, success_protocol=HOLD_PROTOCOL,
                    transport_required=False)


class StationaryGraspHold:
    """Latch actual achieved base pose at confirmed bilateral target contact.

    Remains latched even if contact is lost: continue pose servo + close, reset
    acceptance timer and wait for recovery or ordinary timeout/safety failure.
    No further policy queries or future waypoints are executed after triggering.
    """
    def __init__(self):
        self.pose = None
        self.trigger_step = None

    @property
    def active(self):
        return self.pose is not None

    def observe(self, evaluation, T_base_gripper, step):
        from .waypoint_execution import rigid
        if not self.active and contact_ready(evaluation):
            self.pose = rigid(T_base_gripper, 'achieved hold pose')
            self.trigger_step = step
            return True
        return False

    def action(self, T_base_site, T_GS):
        if not self.active:
            raise RuntimeError('Hold pose has not been latched')
        from .waypoint_execution import tracking_action
        from .visual_waypoint import pose6
        action, audit = tracking_action(pose6(self.pose), T_base_site, T_GS, 1.)
        audit.update(source='contact-triggered stationary hold', phase='hold',
                     hold_trigger_step=self.trigger_step)
        return action, audit
