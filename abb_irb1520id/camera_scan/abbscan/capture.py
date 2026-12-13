"""Stop-and-capture settle decision (pure logic, unit-tested without ROS)."""
import numpy as np


class CaptureStateMachine:
    """Pure logic of the settle/ready/done decision (unit-tested without ROS)."""

    def __init__(self, q_target, q_tol, dq_tol, window_s, timeout_s):
        self.q_target = np.asarray(q_target, float)
        self.q_tol, self.dq_tol, self.window, self.timeout = q_tol, dq_tol, window_s, timeout_s
        self.t0 = None
        self.inside_since = None
        self.state = 'settling'

    def update(self, t, q, dq):
        if self.state != 'settling':
            return self.state
        if self.t0 is None:
            self.t0 = t
        ok = np.max(np.abs(np.asarray(q) - self.q_target)) <= self.q_tol and np.max(np.abs(dq)) <= self.dq_tol
        if ok:
            self.inside_since = t if self.inside_since is None else self.inside_since
            if t - self.inside_since >= self.window:
                self.state = 'ready'
        else:
            self.inside_since = None
        if self.state == 'settling' and t - self.t0 > self.timeout:
            self.state = 'settle_timeout'
        return self.state
