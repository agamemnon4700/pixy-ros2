"""A stand-in camera with made-up ranges, for the tests and for running the node with no hardware (device:=fake)."""

from . import probe


def _control(cid, name, lo, hi, step=1, default=0, kind=1, menu=None):
    return probe.Control(cid, name, kind, lo, hi, step, default, 0, menu)


class FakeDevice:
    def __init__(self, pan_step=3600, tilt_step=3600):
        self._controls = {c.id: c for c in (
            _control(probe.PAN_ABSOLUTE, "Pan, Absolute", -540000, 540000, pan_step),
            _control(probe.TILT_ABSOLUTE, "Tilt, Absolute", -324000, 324000, tilt_step),
            _control(probe.ZOOM_ABSOLUTE, "Zoom, Absolute", 100, 400, 1, 100),
            _control(probe.BRIGHTNESS, "Brightness", 0, 100, 1, 50),
            _control(probe.GAIN, "Gain", 0, 100),
            _control(probe.EXPOSURE_AUTO, "Auto Exposure", 0, 3, 1, 3, probe.CTRL_TYPE_MENU, {1: "Manual Mode", 3: "Aperture Priority Mode"}),
            _control(probe.EXPOSURE_ABSOLUTE, "Exposure Time, Absolute", 1, 5000, 1, 157),
        )}
        self.values = {cid: c.default for cid, c in self._controls.items()}
        self.writes = []
        self.closed = False

    def controls(self):
        return dict(self._controls)

    def get(self, cid):
        return self.values[cid]

    def set(self, cid, value):
        self.values[cid] = int(value)
        self.writes.append((cid, int(value)))

    def close(self):
        self.closed = True
