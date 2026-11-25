"""Jazzy route following for the existing competition planner and output gate."""
import json
import os
from select import select
import socket
from threading import Event, Thread

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from .speed_schedule import AdaptiveTracker


class MissionController(Node):
    def __init__(self, listener):
        super().__init__("competition_controller",namespace="spark_ros2_score")
        self.listener = listener
        self.client = None
        self.tracker = None
        self.status = self.create_publisher(String,"competition/controller_state",1)
        self.stopping = Event()
        self.handled = Event()
        self.socket_ready = self.create_guard_condition(self.on_socket_ready)
        self.watcher = Thread(target=self.watch_socket,daemon=True)
        self.watcher.start()

    def watch_socket(self):
        while not self.stopping.is_set() and rclpy.ok():
            stream = self.client if self.client is not None else self.listener
            readable,_,_ = select([stream],[],[],.25)
            if not readable:
                continue
            self.handled.clear()
            if self.stopping.is_set() or not rclpy.ok():
                return
            self.socket_ready.trigger()
            self.handled.wait()

    def on_socket_ready(self):
        try:
            self.serve()
        finally:
            self.handled.set()

    def stop_watcher(self):
        self.stopping.set()
        self.handled.set()
        self.watcher.join()

    def close_route(self):
        if self.client is not None:
            self.client.close()
        self.client = self.tracker = None

    def respond(self, message):
        self.client.sendall(json.dumps(message,allow_nan=False).encode())

    def serve(self):
        try:
            if self.client is None:
                self.client,_ = self.listener.accept()
                self.client.setblocking(False)
            packet = self.client.recv(131072)
        except BlockingIOError:
            return
        except OSError:
            self.close_route()
            return
        if not packet:
            self.close_route()
            return
        try:
            request = json.loads(packet)
            if request["operation"]=="open" and self.tracker is None:
                self.tracker = AdaptiveTracker(request["points"],request["yaw"],request["xy"],
                                               request["angle"],request["speed"],request["contact_end"],
                                               **request["options"])
                self.respond({"ready":True})
                self.status.publish(String(data="tracking_route_with_ros2"))
                return
            if request["operation"]!="step" or self.tracker is None:
                raise ValueError("no prepared ROS 2 route")
            tracker = self.tracker
            tracker.v = request["initial_v"]
            command = tracker.command(request["pose"],request["measured_w"],request["dt"],
                                      request["in_contact"],measured_v=request["measured_v"],
                                      forward_clearance=request["forward_clearance"])
            self.respond(dict(linear=command[0],angular=command[1],progress=tracker.progress,
                              position_reached=tracker.position_reached))
        except OSError:
            self.close_route()
        except (KeyError,TypeError,ValueError,IndexError) as error:
            try:
                self.respond({"error":str(error)})
            finally:
                self.close_route()


def main():
    endpoint = os.environ["SUAT_ROS2_TRACKER_SOCKET"]
    with socket.socket(socket.AF_UNIX,socket.SOCK_SEQPACKET) as listener:
        listener.bind(endpoint)
        listener.listen(1)
        listener.setblocking(False)
        rclpy.init()
        controller = MissionController(listener)
        try:
            rclpy.spin(controller)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            controller.stop_watcher()
            controller.close_route()
            controller.destroy_node()
            rclpy.try_shutdown()


if __name__=="__main__":
    main()
