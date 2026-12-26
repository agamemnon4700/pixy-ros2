import errno
import io
import os
import struct

from pixy_ros2 import probe


def test_ioctl_numbers_match_the_kernel_headers():
    assert probe.VIDIOC_QUERYCAP == 0x80685600
    assert probe.VIDIOC_ENUM_FMT == 0xC0405602
    assert probe.VIDIOC_G_CTRL == 0xC008561B
    assert probe.VIDIOC_S_CTRL == 0xC008561C
    assert probe.VIDIOC_QUERYCTRL == 0xC0445624
    assert probe.VIDIOC_QUERYMENU == 0xC02C5625
    assert probe.VIDIOC_ENUM_FRAMESIZES == 0xC02C564A
    assert probe.VIDIOC_ENUM_FRAMEINTERVALS == 0xC034564B


class Kernel:
    """Answers the ioctls like a UVC camera with pan, tilt and an exposure menu."""

    def __init__(self, caps=probe.CAP_VIDEO_CAPTURE):
        self.caps, self.asked = caps, []
        self.controls = [
            (probe.EXPOSURE_AUTO, 3, b"Auto Exposure", 0, 3, 1, 3),
            (probe.PAN_ABSOLUTE, 1, b"Pan, Absolute", -540000, 540000, 3600, 0),
            (probe.TILT_ABSOLUTE, 1, b"Tilt, Absolute", -324000, 324000, 3600, 0),
        ]

    def __call__(self, _fd, request, buf):
        self.asked.append(request)

        def put(fmt, *values):
            buf[:] = struct.pack(fmt, *values)

        def end():
            raise OSError(errno.EINVAL, "end")

        if request == probe.VIDIOC_QUERYCAP:
            put(probe.QUERYCAP_FMT, b"uvcvideo", b"EMEET PIXY", b"usb-1", 0, self.caps | probe.CAP_DEVICE_CAPS, self.caps, 0, 0, 0)
        elif request == probe.VIDIOC_QUERYCTRL:
            after = struct.unpack_from("I", buf)[0] & ~probe.CTRL_FLAG_NEXT
            found = [c for c in self.controls if c[0] > after]
            if not found:
                end()
            put(probe.QUERYCTRL_FMT, *found[0], 0, 0, 0)
        elif request == probe.VIDIOC_QUERYMENU:
            cid, index = struct.unpack_from("II", buf)
            if index not in (1, 3):
                end()
            put(probe.QUERYMENU_FMT, cid, index, b"Manual Mode" if index == 1 else b"Aperture Priority Mode", 0)
        elif request == probe.VIDIOC_G_CTRL:
            put(probe.CONTROL_FMT, struct.unpack_from("I", buf)[0], 7200)
        elif request == probe.VIDIOC_ENUM_FMT:
            if struct.unpack_from("I", buf)[0]:
                end()
            put(probe.FMTDESC_FMT, 0, 1, 1, b"Motion-JPEG", struct.unpack("<I", b"MJPG")[0], 0, 0, 0, 0)
        elif request == probe.VIDIOC_ENUM_FRAMESIZES:
            index, code = struct.unpack_from("II", buf)
            if index:
                end()
            put(probe.FRMSIZE_FMT, 0, code, 1, 640, 480, 0, 0, 0, 0, 0, 0)
        elif request == probe.VIDIOC_ENUM_FRAMEINTERVALS:
            index, code, width, height = struct.unpack_from("IIII", buf)
            if index:
                end()
            put(probe.FRMIVAL_FMT, 0, code, width, height, 1, 1, 30, 0, 0, 0, 0, 0, 0)
        else:
            raise AssertionError("the probe made a request it should not: %x" % request)


def tree(tmp_path):
    """A small fake /sys and /proc: one other camera, then the PIXY with a picture node, a metadata node and a microphone."""
    def usb(name, vendor, product):
        path = tmp_path / "devices" / name
        (path / "1.0").mkdir(parents=True)
        for key, value in (("idVendor", vendor), ("idProduct", product), ("product", name), ("bMaxPower", "500mA")):
            (path / key).write_text(value + "\n")
        return path / "1.0"

    other, pixy = usb("other", "1111", "2222"), usb("pixy", "328f", "00c0")
    for cls, name, target in (("video4linux", "video0", other), ("video4linux", "video2", pixy), ("video4linux", "video3", pixy), ("sound", "card1", pixy)):
        node = tmp_path / "sys" / "class" / cls / name
        node.mkdir(parents=True)
        os.symlink(target, node / "device", target_is_directory=True)
    card = tmp_path / "proc" / "asound" / "card1"
    (card / "pcm0c").mkdir(parents=True)
    (card / "id").write_text("PIXY\n")
    return str(tmp_path / "sys"), str(tmp_path / "proc")


def symlinks_work(tmp_path):
    try:
        os.symlink(tmp_path, tmp_path / "link", target_is_directory=True)
    except OSError:
        return False
    return True


def test_report_reads_everything_and_changes_nothing(tmp_path):
    import pytest

    if not symlinks_work(tmp_path):
        pytest.skip("no symlinks on this machine")
    sysfs, proc = tree(tmp_path)
    kernels = {"/dev/video2": Kernel(), "/dev/video3": Kernel(probe.CAP_META_CAPTURE)}
    open_device = lambda path: probe.V4L2Device(path, ioctl=kernels[path])
    out = io.StringIO()
    assert probe.report(out, sysfs, proc, open_device=open_device) == 0
    text = out.getvalue()
    for expected in ("/dev/video0: ? (not the camera asked about)", "video streams that give pictures: 1", "pan control: yes", "tilt control: yes",
                     "zoom control: NO", "1: Manual Mode", "MJPG (Motion-JPEG): 640x480@30", "min -540000 max 540000 step 3600",
                     "microphone on this camera: yes"):
        assert expected in text, text
    assert all(probe.VIDIOC_S_CTRL not in k.asked for k in kernels.values())
    assert probe.find_video_nodes(sysfs) == ["/dev/video2", "/dev/video3"]
    assert probe.find_capture_node(sysfs, open_device=open_device) == "/dev/video2"


def test_report_without_the_camera(tmp_path):
    out = io.StringIO()
    assert probe.report(out, str(tmp_path), str(tmp_path)) == 1
    assert "camera 328f:00c0: NOT FOUND" in out.getvalue()
