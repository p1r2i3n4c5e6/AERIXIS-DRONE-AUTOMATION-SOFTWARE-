"""Kalman filter on the tracked person's bearing for the A8 gimbal (2026-11-17).

The gimbal loop used to aim ahead with the person's speed *in the image* (px/s, an EMA). While the
gimbal turns, the image moves too, so that speed mixes the person's motion with the camera's own
rotation, and the aim-ahead overshoots or lags. Here the person's direction is tracked as

    bearing = angle in the picture + k * gimbal angle at the frame's time      (per axis)

with a constant-velocity Kalman filter (state: bearing, rate). The 50 Hz loop asks for the bearing
predicted to "now + lead", subtracts the gimbal's current angle and gets the offset the person will
have in the picture, which the existing controller (deadband, gains, smoothing) then uses unchanged.

k (+1 or -1) relates the SIYI attitude angle to the picture axis. It is not guessed: it is learned
from the gimbal's own response in the control loop (``learn``): the loop knows which way its speed
command moves the picture (the controller corrects a positive picture error with command sign s) and
the attitude feed reports which way the angle then changes (sign a). Turning toward +picture changes
the angle with sign a*s, so k = a*s. (Learning it from bearing smoothness does not work: while the
gimbal follows the person well, both signs give an equally smooth bearing.) Until k is known, and
whenever the attitude is missing or older than ``max_attitude_age``, ``predict_offset`` returns None
and the caller keeps its old image-plane method.
"""
import math


class AxisKalman:
    """1-D constant-velocity Kalman filter: state (angle deg, rate deg/s)."""

    def __init__(self, accel_sigma=60.0, meas_sigma=0.7):
        self.q = accel_sigma ** 2
        self.r = meas_sigma ** 2
        self.x = None              # [angle, rate]
        self.p = None              # 2x2 covariance
        self.t = None

    def reset(self):
        self.x = self.p = self.t = None

    def _predict(self, t):
        dt = max(0.0, t - self.t)
        a, v = self.x
        p00, p01, p10, p11 = self.p[0][0], self.p[0][1], self.p[1][0], self.p[1][1]
        q = self.q
        x = [a + v * dt, v]                       # x = F x ; P = F P F' + Q (white acceleration)
        n00 = p00 + dt * (p10 + p01) + dt * dt * p11 + q * dt ** 4 / 4.0
        n01 = p01 + dt * p11 + q * dt ** 3 / 2.0
        n10 = p10 + dt * p11 + q * dt ** 3 / 2.0
        n11 = p11 + q * dt * dt
        return x, [[n00, n01], [n10, n11]]

    def update(self, t, z):
        """Add a measurement; returns the normalised innovation squared (0 for the first one)."""
        if self.x is None:
            self.x, self.p, self.t = [z, 0.0], [[self.r, 0.0], [0.0, 400.0]], t
            return 0.0
        x, p = self._predict(t)
        s = p[0][0] + self.r
        y = z - x[0]
        k0, k1 = p[0][0] / s, p[1][0] / s
        self.x = [x[0] + k0 * y, x[1] + k1 * y]
        self.p = [[(1 - k0) * p[0][0], (1 - k0) * p[0][1]],
                  [p[1][0] - k1 * p[0][0], p[1][1] - k1 * p[0][1]]]
        self.t = t
        return y * y / s

    def at(self, t):
        """(angle, rate) predicted to time t (no update)."""
        if self.x is None:
            return None
        return self.x[0] + self.x[1] * max(0.0, t - self.t), self.x[1]


class SignedAxis:
    """One picture axis: both sign hypotheses are filtered until the sign is learned."""

    def __init__(self, name, accel_sigma=60.0, meas_sigma=0.7, min_samples=15, log=None):
        self.name = name
        self.filters = {+1: AxisKalman(accel_sigma, meas_sigma), -1: AxisKalman(accel_sigma, meas_sigma)}
        self.sign = None
        self.min_samples = min_samples
        self.log = log
        self.response = 0.0          # sum of command * measured angle rate
        self.response_n = 0
        self.response_agree = 0      # samples whose sign agrees with the running sum's sign
        self.response_pos = 0        # samples with command * rate > 0
        self.correction = 0          # sum of sign(command * picture error)
        self.correction_n = 0

    def reset(self):
        for f in self.filters.values():
            f.reset()

    def learn(self, command, picture_error, angle_rate, deadband):
        """One control-loop sample: command sent (any unit, signed), the picture error it corrects
        (-1..1) and the measured angle rate (deg/s) of the gimbal."""
        if self.sign is not None:
            return
        if abs(command) >= 1e-6 and abs(picture_error) > deadband:
            self.correction += 1 if command * picture_error > 0 else -1
            self.correction_n += 1
        if abs(command) >= 10 and abs(angle_rate) >= 2.0:
            self.response += command * angle_rate
            self.response_n += 1
            self.response_pos += 1 if command * angle_rate > 0 else 0
        # Both directions must be clear: >= 75 % of the samples agree (2026-11-17: with the A8 answering
        # mostly to another port, the few samples that arrived gave the wrong sign by their sum).
        agree = max(self.response_pos, self.response_n - self.response_pos)
        if (self.response_n >= self.min_samples and self.correction_n >= self.min_samples and
                agree >= 0.75 * self.response_n and
                abs(self.correction) >= 0.8 * self.correction_n and self.response != 0.0):
            a = 1 if self.response > 0 else -1
            s = 1 if self.correction > 0 else -1
            self.sign = a * s
            if self.log:
                self.log.info('Bearing Kalman: %s sign learned = %+d (gimbal response %+d, controller %+d, '
                              '%d samples)', self.name, self.sign, a, s, self.response_n)

    def observe(self, t, offset_deg, gimbal_deg):
        for k in ((self.sign,) if self.sign else (+1, -1)):
            z = offset_deg + k * gimbal_deg
            if self.filters[k].update(t, z) > 25.0:      # 5 sigma: a jump (re-seed, new box): restart
                self.filters[k].reset()
                self.filters[k].update(t, z)

    def offset_at(self, t, gimbal_deg_now):
        """Predicted offset of the person in the picture (deg) at time t, or None."""
        if self.sign is None:
            return None
        state = self.filters[self.sign].at(t)
        if state is None:
            return None
        return state[0] - self.sign * gimbal_deg_now


class BearingEstimator:
    """Yaw and pitch bearings of the locked person, from picture position + A8 attitude."""

    def __init__(self, hfov_deg, vfov_deg, max_attitude_age=0.3, log=None, **axis_kw):
        self.tan_h = math.tan(math.radians(hfov_deg) / 2.0)
        self.tan_v = math.tan(math.radians(vfov_deg) / 2.0)
        self.max_attitude_age = max_attitude_age
        self.x = SignedAxis('yaw', log=log, **axis_kw)
        self.y = SignedAxis('pitch', log=log, **axis_kw)
        self.ident = None

    def _gimbal(self, attitude, t, now):
        """Gimbal (yaw, pitch, yaw_rate, pitch_rate) at time t from an attitude sample taken
        attitude['age_s'] before ``now``; None when missing or too old."""
        if not attitude or attitude.get('age_s', 99.0) > self.max_attitude_age:
            return None
        dt = t - (now - attitude['age_s'])
        if abs(dt) > 0.5:
            return None
        return (attitude['yaw'] + attitude.get('yaw_rate', 0.0) * dt,
                attitude['pitch'] + attitude.get('pitch_rate', 0.0) * dt,
                attitude.get('yaw_rate', 0.0), attitude.get('pitch_rate', 0.0))

    def learn(self, command_x, command_y, err_x, err_y, attitude, deadband):
        """Control-loop sample for the sign: commands sent, picture errors they correct, attitude."""
        if not attitude or attitude.get('age_s', 99.0) > self.max_attitude_age:
            return
        self.x.learn(command_x, err_x, attitude.get('yaw_rate', 0.0), deadband)
        self.y.learn(command_y, err_y, attitude.get('pitch_rate', 0.0), deadband)

    def observe(self, ident, cx, cy, w, h, t_obs, attitude, now):
        """A new observation of the locked person at picture (cx, cy) in a w x h frame."""
        if ident != self.ident:
            self.ident = ident
            self.x.reset()
            self.y.reset()
        g = self._gimbal(attitude, t_obs, now)
        if g is None:
            return
        ox = math.degrees(math.atan(((cx - w / 2.0) / (w / 2.0)) * self.tan_h))
        oy = math.degrees(math.atan(((cy - h / 2.0) / (h / 2.0)) * self.tan_v))
        self.x.observe(t_obs, ox, g[0])
        self.y.observe(t_obs, oy, g[1])

    def predict_offset(self, t, attitude, now):
        """Normalised picture offsets (-1..1 like (cx - w/2)/(w/2)) predicted at time t, or None."""
        g = self._gimbal(attitude, now, now)
        if g is None:
            return None
        ox = self.x.offset_at(t, g[0])
        oy = self.y.offset_at(t, g[1])
        if ox is None or oy is None or abs(ox) >= 89.0 or abs(oy) >= 89.0:
            return None
        return (math.tan(math.radians(ox)) / self.tan_h, math.tan(math.radians(oy)) / self.tan_v)

    def reset(self):
        self.ident = None
        self.x.reset()
        self.y.reset()

    def status(self):
        return dict(yaw_sign=self.x.sign, pitch_sign=self.y.sign)
