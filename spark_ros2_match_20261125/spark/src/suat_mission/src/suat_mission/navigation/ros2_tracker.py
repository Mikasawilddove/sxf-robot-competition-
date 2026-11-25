"""Use the candidate's Jazzy controller under the existing navigation lease."""
import json
import math
import socket

from .path_tracker import PathTracker


class Ros2Tracker(PathTracker):
    def __init__(self, endpoint, points, yaw, xy, angle, speed, contact_end, **options):
        super().__init__(points,yaw,xy,angle,speed,contact_end,**options)
        self.connection = socket.socket(socket.AF_UNIX,socket.SOCK_SEQPACKET)
        try:
            self.connection.settimeout(.8)
            self.connection.connect(endpoint)
            self.request(dict(operation="open",points=self.points,yaw=yaw,xy=xy,angle=angle,
                              speed=speed,contact_end=contact_end,options=options))
            self.connection.settimeout(.040)
        except Exception:
            self.close()
            raise

    def request(self, message):
        try:
            self.connection.sendall(json.dumps(message,allow_nan=False).encode())
            packet = self.connection.recv(131072)
            if not packet:
                raise RuntimeError("ROS 2 controller disconnected")
            response = json.loads(packet)
            if "error" in response:
                raise RuntimeError("ROS 2 controller: "+response["error"])
            return response
        except (OSError,ValueError,RuntimeError):
            self.close()
            raise

    def command(self, pose, measured_w, dt, in_contact, *, measured_v=0., forward_clearance=None):
        result = self.request(dict(operation="step",pose=pose,measured_w=measured_w,dt=dt,
                                   in_contact=in_contact,measured_v=measured_v,
                                   forward_clearance=forward_clearance,initial_v=self.v))
        v,w = result["linear"],result["angular"]
        if not math.isfinite(v) or not math.isfinite(w):
            self.close()
            raise ValueError("ROS 2 returned an invalid velocity")
        self.v,self.w = v,w
        self.position_reached = result["position_reached"]
        self.progress = result["progress"]
        return v,w

    def close(self):
        self.connection.close()
