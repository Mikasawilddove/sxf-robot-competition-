"""Dispatch a single pick/release preview after confirmed stop and arm readiness."""
import json
from pathlib import Path
from threading import Lock
import time

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from .grasp_handoff import Geometry, Job, Stop, fresh_for_stop, vector
from .handling_policy import preferred_floor_candidate, view_preview


class Handoff(Node):
    def __init__(self):
        super().__init__("grasp_place_handoff",namespace="spark_ros2_score")
        root = self.declare_parameter("baseline_root","").value
        self.geometry = Geometry(root)
        path = Path(root).resolve().parent/"config/visual_floor_placement_seeds.json"
        self.floor_seeds = json.loads(path.read_text(encoding="utf-8")) if path.is_file() else {}
        self.lock = Lock()
        self.job = self.stop = self.prepared = None
        self.latest_scene = None
        self.emitted = False
        self.last_frame = 0
        self.state_group = MutuallyExclusiveCallbackGroup()
        self.scene_group = MutuallyExclusiveCallbackGroup()
        self.recheck = self.create_guard_condition(self.try_latest,callback_group=self.scene_group)
        self.ready = self.create_publisher(String,"preview/manipulation",10)
        self.preparation = self.create_publisher(String,"preview/pickup_view_preparation",10)
        self.create_subscription(String,"replay/manipulation_state",self.on_state,20,
                                 callback_group=self.state_group)
        qos = QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(String,"replay/grasp_instances",self.on_scene,qos,
                                 callback_group=self.scene_group)

    def seconds(self):
        return self.get_clock().now().nanoseconds*1e-9

    def on_state(self, msg):
        try:
            state = json.loads(msg.data)
            request_id, event = state["request_id"],state["event"]
            if event == "prepare":
                self.prepare(state)
                return
            with self.lock:
                if self.job is None or request_id != self.job.request_id or self.emitted:
                    return
                if event in ("moving","cancel"):
                    self.stop = None
                    if event == "cancel":
                        self.job = self.prepared = None
                    return
                if event != "stopped" or state["station"] != self.job.station or self.stop is not None:
                    return
                stamp, view_stamp = vector([state["stamp"],state["arm_ready_stamp"]],2)
                if not 0 < min(stamp,view_stamp) <= max(stamp,view_stamp) <= self.seconds():
                    raise ValueError("invalid stop or arm evidence stamp")
                self.stop = Stop(stamp,view_stamp,vector(state["pose_map"],3),
                                 vector(state["arm_pose_mm"],3))
                result = self.geometry.fixed_at_stop(self.prepared,self.stop)
                if result is not None:
                    self.publish(self.job,self.stop,result)
                else:
                    self.recheck.trigger()
        except (ValueError,TypeError,KeyError,AttributeError) as error:
            self.get_logger().warning(f"ignoring incomplete handoff state: {error}")

    def prepare(self, state):
        required = [state[k] for k in ("request_id","station","operation","object_id",
                                       "label","calibration_id","scene_id")]
        if not all(isinstance(v,str) and v for v in required):
            raise ValueError("handoff job is missing identity")
        job = Job(*required,zone=state.get("zone",""),slot=state.get("slot",0),
                  cup_offset_xy_mm=vector(state.get("cup_offset_xy_mm",[0.,0.]),2))
        if (job.label not in self.geometry.values["object_height_mm"]
                or job.operation not in ("pick","place")
                or job.operation == "place" and (job.zone not in ("A","B","C","D")
                    or job.station != "Collection_"+job.zone or type(job.slot) is not int or job.slot<0)):
            raise ValueError("invalid handoff target")
        prepared = self.geometry.prepare_release(job)
        view = view_preview(self.geometry,state) if job.operation=="pick" else None
        with self.lock:
            if self.job is None or self.job.request_id != job.request_id:
                self.job, self.prepared = job,prepared
                self.stop, self.emitted, self.last_frame = None,False,0
                if view is not None:
                    self.preparation.publish(String(data=json.dumps(dict(view,request_id=job.request_id,
                        station=job.station,motion_authorized=False))))

    def on_scene(self, msg):
        try:
            scene = json.loads(msg.data)
            with self.lock:
                if (self.job is None or scene.get("scene_id") != self.job.scene_id
                        or type(scene.get("version")) is not int):
                    return
                if (self.latest_scene is not None and self.latest_scene["scene_id"] == scene["scene_id"]
                        and self.latest_scene["version"] > scene["version"]):
                    return
                self.latest_scene = scene
            self.try_latest()
        except (ValueError,TypeError,KeyError,AttributeError) as error:
            self.get_logger().warning(f"ignoring incomplete grasp or placement scene: {error}")

    def try_latest(self):
        try:
            with self.lock:
                job,stop = self.job,self.stop
                scene = self.latest_scene
                if (job is None or stop is None or scene is None or self.emitted
                        or not fresh_for_stop(scene,job,stop,self.seconds())
                        or scene["version"] <= self.last_frame):
                    return
                self.last_frame = scene["version"]
            started = time.perf_counter()
            candidate = self.geometry.from_scene(job,scene)
            if candidate is None:
                return
            if candidate["kind"]=="visual_placement_ready" and job.zone in self.floor_seeds:
                preferred = preferred_floor_candidate(self.geometry,job,stop,scene,self.floor_seeds[job.zone])
                if preferred is not None:
                    candidate["preferred_floor_candidate"] = preferred
            candidate["candidate_compute_ms"] = 1000.*(time.perf_counter()-started)
            with self.lock:
                if (self.job is job and self.stop is stop and not self.emitted
                        and fresh_for_stop(scene,job,stop,self.seconds())):
                    self.publish(job,stop,candidate,scene)
        except (ValueError,TypeError,KeyError,AttributeError) as error:
            self.get_logger().warning(f"ignoring incomplete grasp or placement scene: {error}")

    def publish(self, job, stop, candidate, scene=None):
        result = dict(candidate,request_id=job.request_id,station=job.station,
                      object_id=job.object_id,calibration_id=job.calibration_id,
                      stop_stamp=stop.stamp,ready_stamp=self.seconds(),
                      controller_validation_pending=True)
        if scene is not None:
            result.update(scene_id=scene["scene_id"],scene_version=scene["version"],scene_stamp=scene["stamp"])
        self.ready.publish(String(data=json.dumps(result,allow_nan=False)))
        self.emitted = True


def main():
    rclpy.init()
    node = None
    executor = MultiThreadedExecutor(num_threads=2)
    try:
        node = Handoff()
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
