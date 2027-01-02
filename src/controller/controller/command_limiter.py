"""Acceleration and jerk limit on the autonomous speed command.

ROS-free so it can be tested on its own. simple_mux owns an instance and feeds
it the autonomous command only.

THE RULE: this may hold the car back from going faster, never from stopping.

  rising speed    ramped: at most max_accel, reached at most at max_jerk
  lower speed     passed straight through, unless max_decel is set
  stop            at or below STOP_SPEED, not finite, or reverse: passed straight
                  through whatever the settings are

A limit of 0 means "no limit". Nothing here knows a good value for this car;
they have to come from tools/vehicle_dynamics.
"""

import math


class CommandLimiter:
    # [m/s] At or below this a command is a stop. The controller's watchdog, the
    # trailing emergency gap and the mux itself all stop by commanding 0.
    STOP_SPEED = 0.05
    # [s] Longest step one call may integrate. After a stall the ramp continues
    # from where it was instead of jumping by everything it missed.
    MAX_DT = 0.1

    def __init__(self, enabled=False, max_accel=0.0, max_jerk=0.0, max_decel=0.0):
        self.enabled = bool(enabled)
        self.max_accel = float(max_accel)
        self.max_jerk = float(max_jerk)
        self.max_decel = float(max_decel)
        self.reset()

    def reset(self):
        """Forget the ramp. The next command starts from the measured speed."""
        self._speed = None
        self._accel = 0.0
        self._rising = False
        self._time = None

    def update(self, target, now, measured=None):
        """Speed to send for a commanded `target` at time `now` [s].

        `measured` is the car's speed, or None when there is no fresh reading.
        """
        if not self.enabled:
            return target
        target = float(target)
        if not math.isfinite(target):
            self.reset()
            return 0.0
        if target <= self.STOP_SPEED:
            self.reset()
            return target

        dt = 0.0 if self._time is None else now - self._time
        dt = min(max(dt, 0.0), self.MAX_DT)
        self._time = now
        known = measured is not None and math.isfinite(measured)
        if self._speed is None:
            # Without a reading, start from 0: slower than needed is safe.
            self._speed = max(0.0, measured) if known else 0.0

        if target < self._speed:
            self._speed = self._slow_down(target, dt)
            self._accel = 0.0
            self._rising = False
            return self._speed

        if not self._rising:
            # A command that dips for one tick must not make the car brake down
            # to the dip and climb back: it is still doing its old speed. Only
            # when a rise STARTS - the wheels run slightly ahead of the command,
            # and following them every tick would ratchet past the limit.
            if known:
                self._speed = max(self._speed, min(measured, target))
            self._rising = True
        self._speed = self._speed_up(target, dt)
        return self._speed

    def _slow_down(self, target, dt):
        if self.max_decel <= 0.0:
            return target
        return max(target, self._speed - self.max_decel * dt)

    def _speed_up(self, target, dt):
        if self.max_accel <= 0.0 and self.max_jerk <= 0.0:
            return target
        gap = target - self._speed
        accel = self.max_accel if self.max_accel > 0.0 else math.inf
        if self.max_jerk > 0.0:
            accel = min(accel,
                        self._accel + self.max_jerk * dt,
                        # ease off in time to arrive with no acceleration left
                        math.sqrt(2.0 * self.max_jerk * gap))
        self._accel = accel if math.isfinite(accel) else 0.0
        return min(target, self._speed + accel * dt)
