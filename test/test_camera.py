import math

import pytest

from pixy_ros2 import camera as cam
from pixy_ros2 import probe
from pixy_ros2.fake import FakeDevice

PAN, TILT = probe.PAN_ABSOLUTE, probe.TILT_ABSOLUTE


@pytest.fixture(autouse=True)
def no_real_stop_files(monkeypatch, tmp_path):
    monkeypatch.setattr(cam, "DEFAULT_STOP_FILES", (str(tmp_path / "stop"), str(tmp_path / "estop")))
    return tmp_path


def make(**kwargs):
    device = FakeDevice()
    return device, cam.Camera(device, **kwargs)


def move(camera, pan, tilt, **kwargs):
    return camera.move_to(pan, tilt, sleep=lambda _: None, **kwargs)


def test_nothing_moves_until_asked():
    device, camera = make()
    camera.set_target(10, 5)
    camera.cancel()
    assert camera.step(0.05) and device.writes == []


def test_signs_positive_pan_is_left_positive_tilt_is_up():
    device, camera = make()
    assert move(camera, 10, 5) == (10.0, 5.0, False)
    assert device.values[PAN] == -36000 and device.values[TILT] == 18000
    assert camera.position() == (10.0, 5.0)


def test_signs_can_be_flipped():
    device, camera = make(pan_sign=1, tilt_sign=-1)
    move(camera, 10, 5)
    assert device.values[PAN] == 36000 and device.values[TILT] == -18000


@pytest.mark.parametrize("pan,tilt,want", [(500, 0, (60.0, 0.0)), (-500, 90, (-60.0, 30.0)), (0, -90, (0.0, -30.0))])
def test_targets_are_clamped_to_the_limits(pan, tilt, want):
    _, camera = make()
    assert move(camera, pan, tilt) == want + (True,)
    assert camera.position() == want


def test_camera_range_wins_over_wider_limits():
    _, camera = make(limits=((-999, 999), (-999, 999)))
    assert move(camera, 999, -999)[:2] == (150.0, -90.0)


def test_limits_are_rounded_inward_to_the_step():
    _, camera = make(limits=((-10.5, 10.5), (-10.5, 10.5)))
    assert move(camera, 99, -99) == (10.0, -10.0, True)


def test_speed_is_capped():
    device, camera = make(rate_deg_s=20.0)
    camera.set_target(30, 0)
    steps, last = 0, 0
    while not camera.step(0.05):
        assert abs(device.values[PAN] - last) <= 3600          # 20 deg/s * 0.05 s = 1 degree
        last, steps = device.values[PAN], steps + 1
    assert steps + 1 == 30


def test_a_stalled_caller_does_not_jump():
    device, camera = make(rate_deg_s=20.0)
    camera.set_target(30, 0)
    camera.step(60.0)
    assert device.values[PAN] == -2 * 3600


def test_step_smaller_than_the_control_step_still_arrives():
    device, camera = make(rate_deg_s=2.0)                      # 0.1 degree a tick, on a 1 degree grid
    camera.set_target(3, 0)
    for _ in range(100):
        if camera.step(0.05):
            break
    assert device.values[PAN] == -3 * 3600
    assert [v for c, v in device.writes if c == PAN] == [-3600, -7200, -10800]


@pytest.mark.parametrize("name", ["stop", "estop"])
def test_stop_file_refuses_a_target(no_real_stop_files, name):
    device, camera = make()
    (no_real_stop_files / name).write_text("")
    with pytest.raises(cam.Stopped):
        camera.set_target(10, 0)
    assert device.writes == []


def test_stop_file_halts_a_move_and_it_does_not_resume(no_real_stop_files):
    device, camera = make()
    camera.set_target(30, 0)
    camera.step(0.05)
    stop = no_real_stop_files / "estop"
    stop.write_text("")
    with pytest.raises(cam.Stopped):
        camera.step(0.05)
    written = list(device.writes)
    stop.unlink()
    assert camera.step(0.05) and device.writes == written and not camera.moving


def test_extra_stop_file(tmp_path):
    _, camera = make(extra_stop_files=(str(tmp_path / "mine"),))
    (tmp_path / "mine").write_text("")
    with pytest.raises(cam.Stopped):
        camera.set_target(1, 1)


def test_unreadable_stop_file_counts_as_stop(monkeypatch):
    _, camera = make()

    def refuse(path):
        raise PermissionError(path)

    monkeypatch.setattr(cam.os, "stat", refuse)
    with pytest.raises(cam.Stopped):
        camera.set_target(1, 1)


def test_guard_can_stop_a_blocking_move():
    device, camera = make()
    calls = []

    def guard():
        calls.append(1)
        if len(calls) > 4:
            raise RuntimeError("disarmed")

    with pytest.raises(RuntimeError):
        move(camera, 30, 0, guard=guard)
    assert 0 > device.values[PAN] >= -3 * 3600 and not camera.moving


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
def test_bad_numbers_are_refused(bad):
    _, camera = make()
    with pytest.raises(ValueError):
        camera.set_target(bad, 0)


@pytest.mark.parametrize("kwargs", [{"rate_deg_s": 0}, {"rate_deg_s": 1000}, {"pan_sign": 0}, {"limits": ((10, -10), (0, 0))},
                                    {"limits": ((200, 300), (0, 0))}])
def test_bad_settings_are_refused(kwargs):
    with pytest.raises(ValueError):
        make(**kwargs)


def test_camera_without_pan_tilt():
    device = FakeDevice()
    del device._controls[PAN]
    camera = cam.Camera(device)
    assert not camera.can_aim
    with pytest.raises(ValueError):
        camera.set_target(0, 0)
    camera.set_control("brightness", 10)


def test_picture_controls():
    device, camera = make()
    camera.set_auto_exposure(False)
    camera.set_control("exposure", 40)
    camera.set_control("brightness", 30)
    assert device.values[probe.EXPOSURE_AUTO] == 1 and camera.get_control("exposure") == 40
    camera.set_auto_exposure(True)
    assert device.values[probe.EXPOSURE_AUTO] == 3
    with pytest.raises(ValueError):
        camera.set_control("brightness", 101)
    with pytest.raises(ValueError):
        camera.set_control("contrast", 1)                      # this camera has none
    assert camera.get_control("contrast") is None
