"""A PID controller. Nothing else in it."""


class PID:
    def __init__(self):
        self.reset()

    def reset(self):
        self.i = 0.0
        self.d = 0.0                # the smoothed rate of change of the error
        self._prev = None
        self.p_term = self.i_term = self.d_term = self.output = 0.0

    def update(self, error, dt, kp, ki, kd, i_max, d_filter, d_jump, out_max):
        """One step. Returns the correction: kp*e + ki*integral(e) + kd*de/dt."""
        if self._prev is not None and 0.0 < dt <= 0.5:
            change = error - self._prev
            if abs(change) <= d_jump:
                rate = change / dt
                self.d += d_filter * (rate - self.d)
            # else: the error jumped (the lane was re-labelled): no D this frame
            self.i += ki * error * dt
            self.i = max(-i_max, min(i_max, self.i))
        self._prev = error
        self.p_term = kp * error
        self.i_term = self.i
        self.d_term = kd * self.d
        raw = self.p_term + self.i_term + self.d_term
        self.output = max(-out_max, min(out_max, raw))
        if raw != self.output and self.i * error > 0:
            # Saturated: do not keep winding the I part further the same way.
            self.i -= ki * error * dt
            self.i_term = self.i
        return self.output
