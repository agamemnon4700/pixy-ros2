"""Read-only probe of an EMEET PIXY (or any UVC camera) on Linux, and the small V4L2 layer the rest of the package uses.

Standard library only, and in one file, so it also runs on a machine where nothing is installed:

    python3 probe.py                          # on the machine with the camera
    ssh user@robot python3 - < probe.py       # from another machine

It reads the USB identity, the video nodes, their controls and formats, and the audio capture devices. It sets no control, starts no video
stream and records no sound, so nothing moves.
"""

import errno
import os
import struct
import sys

PIXY_ID = ("328f", "00c0")


def _ioc(direction, nr, size):
    return (direction << 30) | (size << 16) | (ord("V") << 8) | nr


_R, _RW = 2, 3
QUERYCAP_FMT = "16s32s32sIII3I"       # struct v4l2_capability, 104 bytes
FMTDESC_FMT = "III32sII3I"            # struct v4l2_fmtdesc, 64 bytes
FRMSIZE_FMT = "III6I2I"               # struct v4l2_frmsizeenum, 44 bytes
FRMIVAL_FMT = "IIIII6I2I"             # struct v4l2_frmivalenum, 52 bytes
QUERYCTRL_FMT = "II32siiiiI2I"        # struct v4l2_queryctrl, 68 bytes
QUERYMENU_FMT = "II32sI"              # struct v4l2_querymenu, 44 bytes
CONTROL_FMT = "Ii"                    # struct v4l2_control, 8 bytes

VIDIOC_QUERYCAP = _ioc(_R, 0, struct.calcsize(QUERYCAP_FMT))
VIDIOC_ENUM_FMT = _ioc(_RW, 2, struct.calcsize(FMTDESC_FMT))
VIDIOC_G_CTRL = _ioc(_RW, 27, struct.calcsize(CONTROL_FMT))
VIDIOC_S_CTRL = _ioc(_RW, 28, struct.calcsize(CONTROL_FMT))
VIDIOC_QUERYCTRL = _ioc(_RW, 36, struct.calcsize(QUERYCTRL_FMT))
VIDIOC_QUERYMENU = _ioc(_RW, 37, struct.calcsize(QUERYMENU_FMT))
VIDIOC_ENUM_FRAMESIZES = _ioc(_RW, 74, struct.calcsize(FRMSIZE_FMT))
VIDIOC_ENUM_FRAMEINTERVALS = _ioc(_RW, 75, struct.calcsize(FRMIVAL_FMT))

CAP_VIDEO_CAPTURE, CAP_META_CAPTURE, CAP_DEVICE_CAPS = 0x1, 0x00800000, 0x80000000
CTRL_FLAG_DISABLED, CTRL_FLAG_READ_ONLY, CTRL_FLAG_INACTIVE, CTRL_FLAG_NEXT = 0x1, 0x4, 0x10, 0x80000000
CTRL_TYPE_MENU, CTRL_TYPE_CLASS = 3, 6

BRIGHTNESS = 0x00980900
CONTRAST = 0x00980901
SATURATION = 0x00980902
AUTO_WHITE_BALANCE = 0x0098090C
GAIN = 0x00980913
BACKLIGHT_COMPENSATION = 0x0098091C
EXPOSURE_AUTO = 0x009A0901            # menu: 1 = manual, 3 = automatic (aperture priority) on UVC cameras
EXPOSURE_ABSOLUTE = 0x009A0902        # units of 100 microseconds
PAN_ABSOLUTE = 0x009A0908             # units of 1/3600 degree
TILT_ABSOLUTE = 0x009A0909            # units of 1/3600 degree
ZOOM_ABSOLUTE = 0x009A090D


class Control:
    def __init__(self, cid, name, kind, minimum, maximum, step, default, flags=0, menu=None):
        self.id, self.name, self.type = cid, name, kind
        self.minimum, self.maximum, self.step, self.default = minimum, maximum, step, default
        self.flags, self.menu = flags, menu or {}


class V4L2Device:
    """One /dev/videoN, spoken to with ioctls (no v4l-utils, no vendor driver)."""

    def __init__(self, path, ioctl=None):
        self.path, self.fd = path, None
        if ioctl is None:
            import fcntl                                # Linux only

            ioctl = fcntl.ioctl
            self.fd = os.open(path, os.O_RDWR | os.O_NONBLOCK)
        self._ioctl = ioctl

    def close(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None

    def _call(self, request, fmt, *values):
        buf = bytearray(struct.pack(fmt, *values))
        self._ioctl(self.fd, request, buf)
        return struct.unpack(fmt, buf)

    def capabilities(self):
        driver, card, bus, _version, caps, device_caps = self._call(VIDIOC_QUERYCAP, QUERYCAP_FMT, b"", b"", b"", 0, 0, 0, 0, 0, 0)[:6]
        return {"driver": _text(driver), "card": _text(card), "bus": _text(bus), "caps": device_caps if caps & CAP_DEVICE_CAPS else caps}

    def _enumerate(self, request, fmt, make_args):
        index = 0
        while True:
            try:
                yield self._call(request, fmt, *make_args(index))
            except OSError as error:
                if error.errno == errno.EINVAL:         # the normal end of a V4L2 list
                    return
                raise
            index += 1

    def controls(self):
        found, last = {}, 0
        while True:
            try:
                got = self._call(VIDIOC_QUERYCTRL, QUERYCTRL_FMT, last | CTRL_FLAG_NEXT, 0, b"", 0, 0, 0, 0, 0, 0, 0)
            except OSError as error:
                if error.errno == errno.EINVAL:
                    return found
                raise
            cid, kind, name, minimum, maximum, step, default, flags = got[:8]
            last = cid
            if kind == CTRL_TYPE_CLASS or flags & CTRL_FLAG_DISABLED:
                continue
            menu = self._menu(cid, minimum, maximum) if kind == CTRL_TYPE_MENU else None
            found[cid] = Control(cid, _text(name), kind, minimum, maximum, step, default, flags, menu)

    def _menu(self, cid, minimum, maximum):
        items = {}
        for index in range(minimum, maximum + 1):
            try:
                items[index] = _text(self._call(VIDIOC_QUERYMENU, QUERYMENU_FMT, cid, index, b"", 0)[2])
            except OSError:
                continue                                # menus may have gaps
        return items

    def get(self, cid):
        return self._call(VIDIOC_G_CTRL, CONTROL_FMT, cid, 0)[1]

    def set(self, cid, value):
        self._call(VIDIOC_S_CTRL, CONTROL_FMT, cid, int(value))

    def formats(self):
        """[(fourcc, description, [(width, height, best_fps or None)])] for video capture."""
        out = []
        for got in self._enumerate(VIDIOC_ENUM_FMT, FMTDESC_FMT, lambda i: (i, 1, 0, b"", 0, 0, 0, 0, 0)):
            description, code = _text(got[3]), got[4]
            sizes = []
            for size in self._enumerate(VIDIOC_ENUM_FRAMESIZES, FRMSIZE_FMT, lambda i: (i, code) + (0,) * 9):
                if size[2] != 1:                        # only discrete sizes; UVC cameras list them this way
                    break
                width, height = size[3], size[4]
                rates = [r for r in self._enumerate(VIDIOC_ENUM_FRAMEINTERVALS, FRMIVAL_FMT, lambda i: (i, code, width, height) + (0,) * 9) if r[4] == 1]
                sizes.append((width, height, max((r[6] / r[5] for r in rates if r[5]), default=None)))
            out.append((struct.pack("<I", code).decode("ascii", "replace"), description, sizes))
        return out


def _text(raw):
    return raw.split(b"\0", 1)[0].decode("utf-8", "replace")


def _read(path, default=""):
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return default


def _usb_parent(device_link):
    """The sysfs folder of the USB device behind a video or sound node (the node hangs off one of its interfaces), or None."""
    path = os.path.realpath(device_link)
    for _ in range(4):
        if os.path.exists(os.path.join(path, "idVendor")):
            return path
        path = os.path.dirname(path)
    return None


def usb_info(path):
    keys = ("idVendor", "idProduct", "manufacturer", "product", "bMaxPower", "speed", "bcdDevice")
    return {key: _read(os.path.join(path, key)) for key in keys}


def _nodes(sysfs, cls, prefix):
    base = os.path.join(sysfs, "class", cls)
    try:
        names = os.listdir(base)
    except OSError:
        return []
    numbered = sorted((int(n[len(prefix):]), n) for n in names if n.startswith(prefix) and n[len(prefix):].isdigit())
    out = []
    for number, name in numbered:
        usb = _usb_parent(os.path.join(base, name, "device"))
        out.append((number, name, usb))
    return out


def find_video_nodes(sysfs="/sys", usb_id=PIXY_ID):
    """/dev paths of the video nodes of the camera with this USB ID, lowest number first."""
    found = []
    for _number, name, usb in _nodes(sysfs, "video4linux", "video"):
        if usb and (_read(os.path.join(usb, "idVendor")), _read(os.path.join(usb, "idProduct"))) == tuple(usb_id):
            found.append("/dev/" + name)
    return found


def find_capture_node(sysfs="/sys", usb_id=PIXY_ID, open_device=V4L2Device):
    """The first of the camera's nodes that gives pictures (UVC also makes a metadata node), or None."""
    for path in find_video_nodes(sysfs, usb_id):
        device = open_device(path)
        try:
            if device.capabilities()["caps"] & CAP_VIDEO_CAPTURE:
                return path
        finally:
            device.close()
    return None


def report(out, sysfs="/sys", proc="/proc", usb_id=PIXY_ID, open_device=V4L2Device):
    """Write everything the probe can learn without changing anything. Returns 0 if pan and tilt controls were found, else 1."""
    def say(line=""):
        print(line, file=out)

    say("== video nodes")
    nodes, streams, ptz = _nodes(sysfs, "video4linux", "video"), 0, set()
    for _number, name, usb in nodes:
        info = usb_info(usb) if usb else None
        ours = bool(info) and (info["idVendor"], info["idProduct"]) == tuple(usb_id)
        if not ours:
            say("/dev/%s: %s (not the camera asked about)" % (name, _read(os.path.join(sysfs, "class", "video4linux", name, "name"), "?")))
            continue
        say("/dev/%s: USB %s:%s %s %s, speed %s Mbit/s, declared max power %s, firmware %s" % (
            name, info["idVendor"], info["idProduct"], info["manufacturer"], info["product"], info["speed"], info["bMaxPower"], info["bcdDevice"]))
        try:
            device = open_device("/dev/" + name)
        except OSError as error:
            say("  cannot open: %s" % error)
            continue
        try:
            caps = device.capabilities()
            capture = bool(caps["caps"] & CAP_VIDEO_CAPTURE)
            streams += capture
            say("  card %r, driver %s, %s" % (caps["card"], caps["driver"], "video capture" if capture else "no pictures (metadata)" if caps["caps"] & CAP_META_CAPTURE else "no pictures"))
            if not capture:
                continue
            say("  controls:")
            for control in device.controls().values():
                try:
                    now = device.get(control.id)
                except OSError as error:
                    now = "unreadable (%s)" % os.strerror(error.errno or 0)
                extra = " (inactive)" if control.flags & CTRL_FLAG_INACTIVE else " (read only)" if control.flags & CTRL_FLAG_READ_ONLY else ""
                say("    0x%08x %-34s min %d max %d step %d default %d now %s%s" % (
                    control.id, control.name, control.minimum, control.maximum, control.step, control.default, now, extra))
                for index, label in sorted(control.menu.items()):
                    say("        %d: %s" % (index, label))
                if control.id in (PAN_ABSOLUTE, TILT_ABSOLUTE, ZOOM_ABSOLUTE):
                    ptz.add(control.id)
            say("  formats:")
            for code, description, sizes in device.formats():
                say("    %s (%s): %s" % (code, description, ", ".join("%dx%d%s" % (w, h, "@%g" % fps if fps else "") for w, h, fps in sizes)))
        except OSError as error:
            say("  stopped reading: %s" % error)
        finally:
            device.close()

    say()
    say("== audio capture devices")
    heard = 0
    for number, _name, usb in _nodes(sysfs, "sound", "card"):
        folder = os.path.join(proc, "asound", "card%d" % number)
        try:
            captures = sorted(n for n in os.listdir(folder) if n.startswith("pcm") and n.endswith("c"))
        except OSError:
            captures = []
        if captures:
            ours = bool(usb) and (_read(os.path.join(usb, "idVendor")), _read(os.path.join(usb, "idProduct"))) == tuple(usb_id)
            heard += ours
            say("card %d: %s, %s%s" % (number, _read(os.path.join(folder, "id"), "?"), ", ".join(captures), "  <- this camera" if ours else ""))

    say()
    say("== summary")
    say("camera %s:%s: %s" % (usb_id[0], usb_id[1], "found" if find_video_nodes(sysfs, usb_id) else "NOT FOUND"))
    say("video streams that give pictures: %d" % streams)
    for cid, label in ((PAN_ABSOLUTE, "pan"), (TILT_ABSOLUTE, "tilt"), (ZOOM_ABSOLUTE, "zoom")):
        say("%s control: %s" % (label, "yes" if cid in ptz else "NO"))
    say("microphone on this camera: %s (listed only, not recorded)" % ("yes" if heard else "no"))
    return 0 if {PAN_ABSOLUTE, TILT_ABSOLUTE} <= ptz else 1


def _cli():
    sys.exit(report(sys.stdout))


if __name__ == "__main__":
    _cli()
