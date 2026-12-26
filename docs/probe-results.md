# Probe results: a real EMEET PIXY on a Raspberry Pi 4

Read-only run of `pixy_ros2/probe.py`, 2026-12-25. Nothing was moved and no sound was recorded.

| Item | Result |
| --- | --- |
| USB | `328f:00c0`, firmware 2005, 480 Mbit/s, declared max power 500 mA |
| Video | `/dev/video0` pictures, `/dev/video1` metadata only: **one** picture stream |
| Pan | -540000..540000, step 3600 (±150 degrees in 1 degree steps) |
| Tilt | -324000..324000, step 3600 (±90 degrees) |
| Zoom | 100..150 |
| Exposure | automatic menu 1 (manual) / 3 (automatic, the value found); time 1..5000 |
| Other controls | brightness and gain present |
| Formats | MJPG up to 3840x2160 at 30 and 1920x1080 at 60; YUYV 640x480 at 30 |
| Audio | a capture device named `PIXY` (`pcm0c`), listed only |
| Power | `vcgencmd get_throttled` 0x0, camera idle |

## First move

Same day, supervised, through `Camera.move_to` at 10 degrees a second: pan 0 to +10 and back. The camera reported 0, 10.0, 0; not clamped;
it stayed on USB and `get_throttled` read 0x0. The owner watched it: it turned to its **right** first, although +10 was meant to be
left. So positive camera pan units are its left, and the `pan_sign` default was changed from -1 to 1. Not re-run since the change.

Not measured yet: tilt direction, any tilt move, its own top speed, settling time, power while moving fast or with servos working, pixels per degree,
and whether the microphone records.
