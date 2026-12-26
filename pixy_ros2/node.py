"""The ROS 2 node. Topics are relative, so they can be namespaced or remapped.

Subscribes  pixy/target        geometry_msgs/Vector3   x = pan, y = tilt, in degrees (+pan = left, +tilt = up)
Publishes   pixy/position      geometry_msgs/Vector3   what the camera reports, in degrees
            pixy/joint_states  sensor_msgs/JointState  the same, in radians (pixy_pan, pixy_tilt)
            pixy/status        std_msgs/String         refusals, clamping and errors
Service     pixy/stop          std_srvs/Trigger        drop the current target

The node never moves the camera by itself: not at start-up and not at shutdown.
"""

import math

import rclpy
from geometry_msgs.msg import Vector3
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

from . import camera as cam
from .fake import FakeDevice

TICK_S = 0.05
PICTURE = tuple(cam.CONTROLS) + ("auto_exposure",)


class PixyNode(Node):
    def __init__(self, **kwargs):
        super().__init__("pixy", **kwargs)
        device = self.declare_parameter("device", "").value
        options = {
            "limits": (
                (self.declare_parameter("pan_min", cam.DEFAULT_LIMITS[0][0]).value, self.declare_parameter("pan_max", cam.DEFAULT_LIMITS[0][1]).value),
                (self.declare_parameter("tilt_min", cam.DEFAULT_LIMITS[1][0]).value, self.declare_parameter("tilt_max", cam.DEFAULT_LIMITS[1][1]).value),
            ),
            "rate_deg_s": self.declare_parameter("max_speed", cam.DEFAULT_RATE_DEG_S).value,
            "pan_sign": self.declare_parameter("pan_sign", -1).value,
            "tilt_sign": self.declare_parameter("tilt_sign", 1).value,
            "extra_stop_files": (self.declare_parameter("stop_file", "").value,),
        }
        self.camera = cam.Camera(FakeDevice(), **options) if device == "fake" else cam.open_camera(device, **options)

        self.status = self.create_publisher(String, "pixy/status", 10)
        self.position = self.create_publisher(Vector3, "pixy/position", 10)
        self.joints = self.create_publisher(JointState, "pixy/joint_states", 10)
        self.create_subscription(Vector3, "pixy/target", self.on_target, 1)
        self.create_service(Trigger, "pixy/stop", self.on_stop)

        # Picture settings: unset means "leave the camera as it is". Values given at start-up are applied once.
        loose = ParameterDescriptor(dynamic_typing=True)
        for name in PICTURE:
            value = self.declare_parameter(name, None, loose).value
            if value is not None:
                problem = self._apply(name, value)
                if problem:
                    self.say(problem)
        self.add_on_set_parameters_callback(self.on_parameters)

        self.last_tick = self.get_clock().now()
        self.ticks = 0
        self.create_timer(TICK_S, self.tick)

    def say(self, text):
        self.get_logger().warning(text)
        self.status.publish(String(data=text))

    def _apply(self, name, value):
        try:
            if name == "auto_exposure":
                if not isinstance(value, bool):
                    return "auto_exposure must be true or false"
                self.camera.set_auto_exposure(value)
            else:
                self.camera.set_control(name, value)
        except (ValueError, TypeError, OSError) as error:
            return "%s not set: %s" % (name, error)
        return ""

    def on_parameters(self, parameters):
        for parameter in parameters:
            if parameter.name not in PICTURE:
                return SetParametersResult(successful=False, reason="%s can only be given at start-up" % parameter.name)
        for parameter in parameters:
            problem = self._apply(parameter.name, parameter.value)
            if problem:
                return SetParametersResult(successful=False, reason=problem)
        return SetParametersResult(successful=True)

    def on_target(self, message):
        try:
            pan, tilt, clamped = self.camera.set_target(message.x, message.y)
        except (cam.Stopped, ValueError, OSError) as error:
            self.say("target refused: %s" % error)
            return
        if clamped:
            self.say("target clamped to pan %.1f tilt %.1f" % (pan, tilt))

    def on_stop(self, _request, response):
        self.camera.cancel()
        response.success, response.message = True, "target dropped"
        return response

    def tick(self):
        now = self.get_clock().now()
        dt, self.last_tick = (now - self.last_tick).nanoseconds / 1e9, now
        try:
            self.camera.step(dt)
            self.ticks += 1
            if self.ticks % 2 == 0 and self.camera.can_aim:
                self.publish_position()
        except cam.Stopped as error:
            self.say("stopped: %s" % error)
        except OSError as error:            # unplugged, for example
            self.camera.cancel()
            self.get_logger().error("camera error: %s" % error, throttle_duration_sec=5.0)

    def publish_position(self):
        pan, tilt = self.camera.position()
        self.position.publish(Vector3(x=pan, y=tilt, z=0.0))
        joints = JointState(name=["pixy_pan", "pixy_tilt"], position=[math.radians(pan), math.radians(tilt)])
        joints.header.stamp = self.get_clock().now().to_msg()
        self.joints.publish(joints)

    def destroy_node(self):
        self.camera.cancel()
        self.camera.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PixyNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():              # a signal can shut ROS down in the middle of spin(); anything else is a real error
            raise
    finally:
        if node:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
