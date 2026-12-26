"""Aiming the camera in degrees, safely. Standard library only (no ROS), so other programs can import it.

Degrees: positive pan = the camera's (the robot's) LEFT, positive tilt = UP, 0, 0 = the camera's own centre.

The rules:
- targets are clamped to the configured limits AND the camera's own range;
- the speed is capped by moving the target in small steps (call step() often, or use move_to);
- while any stop file exists nothing moves, and the target is dropped, so removing the file never restarts a move by itself;
- nothing moves until a target is given.
"""

import math
import os
import time

from . import probe

UNITS_PER_DEG = 3600.0
DEFAULT_LIMITS = ((-60.0, 60.0), (-30.0, 30.0))     # pan, tilt. Cautious picks, not the camera's range; widen after watching the ends.
DEFAULT_RATE_DEG_S = 20.0
MAX_RATE_DEG_S = 60.0
MAX_DT_S = 0.1                                      # a stalled caller never turns into a big jump
DEFAULT_STOP_FILES = ("~/.pixy/stop", "~/.winston/estop")

CONTROLS = {
    "brightness": probe.BRIGHTNESS,
    "contrast": probe.CONTRAST,
    "saturation": probe.SATURATION,
    "gain": probe.GAIN,
    "backlight_compensation": probe.BACKLIGHT_COMPENSATION,
    "auto_white_balance": probe.AUTO_WHITE_BALANCE,
    "exposure": probe.EXPOSURE_ABSOLUTE,
    "zoom": probe.ZOOM_ABSOLUTE,
}
EXPOSURE_MANUAL, EXPOSURE_APERTURE_PRIORITY = 1, 3


class Stopped(Exception):
    """A stop file exists (or cannot be checked), so nothing may move."""


class Camera:
    def __init__(self, device, limits=DEFAULT_LIMITS, rate_deg_s=DEFAULT_RATE_DEG_S, pan_sign=-1, tilt_sign=1, extra_stop_files=()):
        """device: a probe.V4L2Device or anything with controls(), get(), set(), close().
        pan_sign, tilt_sign: +1 or -1, camera units to our degrees. The defaults follow the UVC convention (camera: positive pan = clockwise
        seen from above = to its right; positive tilt = up). Not verified on a PIXY: check with a small move and flip if wrong."""
        if pan_sign not in (-1, 1) or tilt_sign not in (-1, 1):
            raise ValueError("pan_sign and tilt_sign must be 1 or -1")
        if not 0 < rate_deg_s <= MAX_RATE_DEG_S:
            raise ValueError("speed must be above 0 and at most %g degrees a second" % MAX_RATE_DEG_S)
        self.device = device
        self.rate = float(rate_deg_s)
        self.signs = (pan_sign, tilt_sign)
        self.stop_files = tuple(os.path.expanduser(p) for p in DEFAULT_STOP_FILES + tuple(extra_stop_files) if p)
        self.controls = device.controls()
        self._ids = (probe.PAN_ABSOLUTE, probe.TILT_ABSOLUTE)
        self.can_aim = all(cid in self.controls for cid in self._ids)
        self.limits = tuple((float(lo), float(hi)) for lo, hi in limits)
        self._bounds = [self._unit_bounds(axis) for axis in range(2)] if self.can_aim else None
        self._target = None             # camera units
        self._pos = None                # camera units, the commanded point of the current move (fractional)
        self._written = None

    def close(self):
        self.device.close()

    # -- units ---------------------------------------------------------------

    def _grid(self, axis):
        control = self.controls[self._ids[axis]]
        return control.minimum, max(1, control.step)

    def _unit_bounds(self, axis):
        """The limits in camera units, on the control's step grid, rounded inward."""
        control, sign = self.controls[self._ids[axis]], self.signs[axis]
        lo_deg, hi_deg = self.limits[axis]
        if not lo_deg <= hi_deg:
            raise ValueError("limits must be (low, high)")
        a, b = sorted((lo_deg * sign * UNITS_PER_DEG, hi_deg * sign * UNITS_PER_DEG))
        low, high = max(a, control.minimum), min(b, control.maximum)
        origin, step = self._grid(axis)
        low = origin + math.ceil((low - origin) / step) * step
        high = origin + math.floor((high - origin) / step) * step
        if low > high:
            raise ValueError("the limits leave nothing of the camera's range")
        return low, high

    def _snap(self, axis, units):
        origin, step = self._grid(axis)
        return int(origin + round((units - origin) / step) * step)

    def _degrees(self, axis, units):
        return units * self.signs[axis] / UNITS_PER_DEG

    # -- motion --------------------------------------------------------------

    def check_stop(self):
        for path in self.stop_files:
            try:
                os.stat(path)
            except (FileNotFoundError, NotADirectoryError):
                continue
            except OSError as error:            # fail closed
                self.cancel()
                raise Stopped("cannot check the stop file %s: %s" % (path, error)) from error
            self.cancel()
            raise Stopped("stop file present: %s" % path)

    def position(self):
        """(pan, tilt) in degrees as the camera reports them. Moves made with the maker's own modes may not show up here."""
        self._need_aim()
        return tuple(self._degrees(axis, self.device.get(cid)) for axis, cid in enumerate(self._ids))

    def _need_aim(self):
        if not self.can_aim:
            raise ValueError("this camera has no pan and tilt controls")

    def set_target(self, pan, tilt):
        """Ask for a new aim. Moves nothing by itself. Returns (pan, tilt, clamped) with the degrees that will actually be aimed at."""
        self._need_aim()
        wanted = (float(pan), float(tilt))
        if not all(math.isfinite(v) for v in wanted):
            raise ValueError("pan and tilt must be finite numbers")
        self.check_stop()
        units, clamped = [], False
        for axis, value in enumerate(wanted):
            lo, hi = self._bounds[axis]
            raw = value * self.signs[axis] * UNITS_PER_DEG
            units.append(self._snap(axis, min(hi, max(lo, raw))))
            clamped = clamped or raw < lo - 0.5 or raw > hi + 0.5
        if self._target is None:                # start from where the camera says it is
            self._written = [self.device.get(cid) for cid in self._ids]
            self._pos = list(map(float, self._written))
        self._target = units
        return self._degrees(0, units[0]), self._degrees(1, units[1]), clamped

    @property
    def moving(self):
        return self._target is not None

    def cancel(self):
        """Drop the target: the camera stays at the last step written."""
        self._target = self._pos = self._written = None

    def step(self, dt):
        """Advance one small step toward the target. Returns True when there is nothing left to do. Raises Stopped."""
        if self._target is None:
            return True
        self.check_stop()
        travel = self.rate * UNITS_PER_DEG * min(MAX_DT_S, max(0.0, float(dt)))
        for axis, cid in enumerate(self._ids):
            gap = self._target[axis] - self._pos[axis]
            self._pos[axis] = float(self._target[axis]) if abs(gap) <= travel else self._pos[axis] + math.copysign(travel, gap)
            value = self._target[axis] if self._pos[axis] == self._target[axis] else self._snap(axis, self._pos[axis])
            if value != self._written[axis]:
                self.device.set(cid, value)
                self._written[axis] = value
        if self._written == self._target:
            self.cancel()
            return True
        return False

    def move_to(self, pan, tilt, guard=None, dt=0.05, sleep=time.sleep):
        """Blocking move at the capped speed. guard() is called before every step and may raise to stop it. Returns (pan, tilt, clamped)."""
        if guard:
            guard()
        aim = self.set_target(pan, tilt)
        try:
            while True:
                if guard:
                    guard()
                if self.step(dt):
                    return aim
                sleep(dt)
        finally:
            self.cancel()

    # -- picture -------------------------------------------------------------

    def get_control(self, name):
        cid = CONTROLS[name]
        return self.device.get(cid) if cid in self.controls else None

    def set_control(self, name, value):
        """Set a picture control by name. Out-of-range values are refused, not clamped."""
        cid = CONTROLS[name]
        control = self.controls.get(cid)
        if control is None:
            raise ValueError("this camera has no %s control" % name)
        value = int(value)
        if not control.minimum <= value <= control.maximum:
            raise ValueError("%s must be %d to %d, not %d" % (name, control.minimum, control.maximum, value))
        self.device.set(cid, value)

    def set_auto_exposure(self, automatic):
        if probe.EXPOSURE_AUTO not in self.controls:
            raise ValueError("this camera has no automatic exposure control")
        self.device.set(probe.EXPOSURE_AUTO, EXPOSURE_APERTURE_PRIORITY if automatic else EXPOSURE_MANUAL)


def open_camera(path="", **options):
    """Open the camera at path, or find the PIXY by its USB ID."""
    path = path or probe.find_capture_node()
    if not path:
        raise OSError("no PIXY found (USB %s:%s)" % probe.PIXY_ID)
    device = probe.V4L2Device(path)
    try:
        return Camera(device, **options)
    except Exception:
        device.close()
        raise
