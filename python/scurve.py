"""The S-shaped curve the PID follows during a lane change.

It is the target position over time: a quintic that goes from where the car is to the centre of the
destination lane, with zero speed and zero acceleration at both ends (the same blend main's lanepath.py
used). So the target never jumps, and the car is not asked to turn hard at the start or the end of a
merge. The follower's PID aims at this target and nothing else: while lane following it is a flat line
at the centre of the lane, while merging it is this S.

Positions are on the course, in lane widths from the left yellow line (the detector's lane_pos).
Time is seconds since the merge started. The curve is in time, not distance: the car has no odometer.
"""


def blend(u):
    """0 -> 1 as u goes 0 -> 1, with zero first and second derivative at both ends."""
    u = min(1.0, max(0.0, u))
    return u * u * u * (10.0 - 15.0 * u + 6.0 * u * u)


class SCurve:
    def __init__(self, start, end, duration):
        self.start = float(start)
        self.end = float(end)
        self.duration = max(float(duration), 0.1)

    def at(self, t):
        """Target position t seconds after the merge started."""
        return self.start + (self.end - self.start) * blend(t / self.duration)

    def done(self, t):
        return t >= self.duration

    def ahead(self, t, count=24):
        """The rest of the curve from time t: [(seconds from t, target position)], ending at the destination."""
        left = max(0.0, self.duration - t)
        return [(left * i / count, self.at(t + left * i / count)) for i in range(count + 1)]
