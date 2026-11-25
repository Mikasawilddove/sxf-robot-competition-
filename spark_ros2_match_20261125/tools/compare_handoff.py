"""Replay three actual field handoffs, optionally through Jazzy DDS."""
import argparse
import base64
from dataclasses import asdict
import json
from pathlib import Path
import re
import struct
import sys
import time

ROOT = Path(__file__).resolve().parent.parent
DATA = ROOT/"replay-data"
sys.path.append(str(ROOT/"ros2/src/spark_score_nav"))
from spark_score_nav.grasp_handoff import Geometry, Job, Stop, fresh_for_stop
from spark_score_nav.handling_policy import preferred_floor_candidate, view_preview


def read_jsonl(name):
    with (DATA/name).open(encoding="utf-8") as stream:
        yield from map(json.loads,stream)


def saved_scenes():
    for row in read_jsonl("topics.jsonl"):
        if row["topic"] != "/suat/perception/grasp_instances":
            continue
        wire = base64.b64decode(row["payload"]["base64"])
        if struct.unpack_from("<I",wire)[0] != len(wire)-4:
            raise ValueError("invalid ROS 1 String serialization in recorded scene")
        yield row["monotonic"],json.loads(wire[4:])


def make_cases():
    nav = [e for e in read_jsonl("events.jsonl") if e["kind"]=="navigation"]
    arm = list(read_jsonl("manipulation_events.jsonl"))
    scenes = list(saved_scenes())
    calibration = scenes[0][1]["calibration_id"]
    sid = scenes[0][1]["scene_id"]

    def case(station, operation, label, object_id, motion, scene=None, zone="", offset=(0.,0.)):
        move = motion["measurement"]["moves"][0]
        leg = [e for e in nav if e["details"]["name"] == station and
               e["monotonic"] < move["sent_at"]][-1]
        if not leg["details"]["stationary"]:
            raise ValueError("field case lacks a stopped base")
        receive, selected = next((r,s) for r,s in scenes if s is scene) if scene is not None else scenes[0]
        clock_offset = (selected["stamp"]-receive
                        + selected["manipulation"]["timing"]["frame_to_publish_s"])
        stopped_at = leg["monotonic"]+clock_offset
        stop = Stop(stopped_at,stopped_at,tuple(leg["details"]["actual_pose"]),
                    tuple(move["from_pose"]["xyz"]))
        job = Job(f"{operation}-{zone or label}",station,operation,object_id,label,
                  calibration,sid,zone,cup_offset_xy_mm=tuple(offset))
        return job,stop,scene,round(move["sent_at"]-leg["monotonic"],3)

    clock = next(e for e in arm if e["phase"]=="first_frame_grasp_plan" and e["object_id"]=="clock-11")
    clock_scene = next(s for _,s in scenes if s["version"]==clock["scene_version"])
    clock_motion = next(e for e in arm if e["phase"]=="approach" and
                        e["at"]>clock["at"] and e.get("measurement"))
    releases = [e for e in arm if e["phase"]=="place_approach" and e.get("measurement")]
    cake = next(e for e in arm if e["phase"]=="first_frame_grasp_plan" and e["object_id"]=="cake-9")
    floor = next(s for _,s in scenes if (s["manipulation"].get("placement") or {}).get("zone")=="B")
    return [
        case("Sorting_W","pick","clock","clock-11",clock_motion,clock_scene),
        case("Collection_A","place","cake","cake-9",releases[0],zone="A",offset=cake["cup_from_center_mm"]),
        case("Collection_B","place","clock","clock-11",releases[1],floor,"B",clock["cup_from_center_mm"]),
    ]


def geometry_replay(cases):
    geometry = Geometry(ROOT/"spark")
    expected = ("grasp_candidate","fixed_first_release","visual_placement_ready")
    out = []
    for index,(job,stop,scene,recorded) in enumerate(cases):
        prepared = geometry.prepare_release(job)
        result = geometry.fixed_at_stop(prepared,stop)
        if result is None:
            assert scene is not None
            assert fresh_for_stop(scene,job,stop,scene["stamp"]+.5)
            assert not fresh_for_stop(scene,job,Stop(stop.stamp,scene["stamp"]+.01,
                                                   stop.pose_map,stop.arm_pose_mm),scene["stamp"]+.5)
            result = geometry.from_scene(job,scene)
        assert result and result["kind"]==expected[index], (job, result)
        print(json.dumps(dict(request=job.request_id,recorded_stop_to_first_arm_s=recorded,
                              result=result["kind"],
                              scene_version=scene["version"] if scene else None)),flush=True)
        out.append(result)
    arm = list(read_jsonl("manipulation_events.jsonl"))
    grasp = next(e for e in arm if e["phase"]=="first_frame_grasp_plan" and e["object_id"]=="clock-11")
    release = next(e for e in arm if e["phase"]=="fixed_first_release_plan" and e["zone"]=="A")
    floor_release = next(e for e in arm if e["phase"]=="collection_release_plan" and e["zone"]=="B")
    for generated, field in ((out[0]["contact_mm"],grasp["contact_mm"]),
                             (out[0]["hover_mm"],grasp["hover_mm"]),
                             (out[1]["release_mm"],release["release_mm"])):
        assert max(abs(a-b) for a,b in zip(generated,field)) < .01,(generated,field)
    sites = out[2]["placement"]["candidates_arm_mm"]
    assert floor_release["plan"]["center_mm"] in [point[:2] for point in sites]
    print(f"B placement: {len(sites)} recorded floor sites, field release retained",flush=True)
    return expected


def field_optimization_replay(cases):
    geometry = Geometry(ROOT/"spark")
    events = list(read_jsonl("manipulation_events.jsonl"))
    first = next(e for e in events if e["phase"]=="unfold_empty_arm" and "measurement" in e)
    ready = next(e for e in events if e["phase"]=="pickup_camera_left" and "measurement" in e)
    folded = first["measurement"]["moves"][0]["from_pose"]["xyz"]
    preview = view_preview(geometry,dict(arm_empty=True,pump_off=True,arm_pose_mm=folded))
    assert preview["status"]=="prepared_awaiting_stop"
    assert list(map(list,preview["view_path_mm"]))==[first["target_mm"],ready["target_mm"]]
    assert view_preview(geometry,dict(arm_empty=True,pump_off=True,
        arm_pose_mm=ready["measured_pose_mm"]))["status"]=="already_clear"
    released = next(e for e in read_jsonl("events.jsonl") if e["kind"]=="navigation"
                    and e["details"]["name"]=="Sorting_W")
    print(json.dumps(dict(view_prepare_path_mm=preview["view_path_mm"],
        recorded_stop_to_view_ready_s=round(ready["at"]-released["monotonic"],3))),flush=True)

    job,stop,scene,_ = cases[2]
    seeds = json.loads((ROOT/"config/visual_floor_placement_seeds.json").read_text(encoding="utf-8"))
    plan = preferred_floor_candidate(geometry,job,stop,scene,seeds[job.zone])
    assert plan is not None and plan["verify_in_firmware"]
    shifted = Stop(stop.stamp,stop.arm_ready_stamp,
                   (stop.pose_map[0]+.06,*stop.pose_map[1:]),stop.arm_pose_mm)
    assert preferred_floor_candidate(geometry,job,shifted,scene,seeds[job.zone]) is None
    placement = scene["manipulation"]["placement"]
    occupied = dict(scene,manipulation=dict(scene["manipulation"],
                        placement=dict(placement,visible_tops=[{"object_id":"stack"}])))
    assert preferred_floor_candidate(geometry,job,stop,occupied,seeds[job.zone]) is None
    serial_log = json.loads((DATA/"arm_serial_trace.json").read_text(encoding="utf-8"))
    timing = next(e for e in events if e["phase"]=="placement_plan_timing" and e["zone"]=="B")
    started = timing["at"]-timing["plan_seconds"]
    replies = {e["reply"]["sequence"]:e["reply"] for e in serial_log if "reply" in e}
    checks = {}
    for e in serial_log:
        if e.get("command","").startswith("M2222 ") and started<=e["time"]<=timing["at"]:
            xyz = tuple(map(float,re.findall(r"[XYZ](-?\d+\.\d+)",e["command"])))
            reply = replies[e["sequence"]]
            checks[xyz] = (reply["payload"][0], reply["received_at"]-e["time"])
    pair = tuple(tuple(round(n,4) for n in plan[key]) for key in ("release_mm","approach_mm"))
    assert all(checks[xyz][0]=="V1" for xyz in pair)
    print(json.dumps(dict(zone="B",recorded_planning_s=round(timing["plan_seconds"],4),
        former_visibility_s=round(timing["view_seconds"],4),recorded_ik_queries=len(checks),
        recorded_ik_wait_s=round(sum(t[1] for t in checks.values()),4),
        preferred_pair_recorded_results=[checks[xyz][0] for xyz in pair],
        preferred_release_mm=pair[0])),flush=True)
    return folded


def dds_replay(cases,expected,folded):
    import os
    import threading
    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from std_msgs.msg import String
    from spark_score_nav.handoff_node import Handoff

    assert os.environ.get("ROS_DISTRO")=="jazzy"
    rclpy.init(args=["--ros-args","-p",f"baseline_root:={ROOT/'spark'}"])
    handoff = Handoff()
    probe = Node("handoff_replay",namespace="spark_ros2_score")
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(handoff)
    executor.add_node(probe)
    received = []
    prepared = []
    state = probe.create_publisher(String,"replay/manipulation_state",20)
    frames = probe.create_publisher(String,"replay/grasp_instances",1)
    feedback = probe.create_subscription(String,"preview/manipulation",
                                         lambda m: received.append((time.monotonic(),json.loads(m.data))),10)
    prep_feedback = probe.create_subscription(String,"preview/pickup_view_preparation",
                                               lambda m: prepared.append(json.loads(m.data)),10)
    thread = threading.Thread(target=executor.spin,daemon=True)
    thread.start()

    def send(pub,value):
        pub.publish(String(data=json.dumps(value,allow_nan=False)))

    try:
        end = time.monotonic()+3.
        while time.monotonic()<end and (not state.get_subscription_count() or not frames.get_subscription_count()
                                        or not feedback.get_publisher_count() or not prep_feedback.get_publisher_count()):
            time.sleep(.01)
        assert state.get_subscription_count()==frames.get_subscription_count()==feedback.get_publisher_count()==1
        for index,(job,recorded,scene,_) in enumerate(cases):
            send(state,dict(asdict(job),event="prepare",arm_empty=index==0,
                            pump_off=index==0,arm_pose_mm=folded))
            time.sleep(.04)
            if index==0:
                assert len(prepared)==1 and prepared[0]["motion_authorized"] is False
            now = probe.get_clock().now().nanoseconds*1e-9
            stop = dict(event="stopped",request_id=job.request_id,station=job.station,
                        stamp=now-.22,arm_ready_stamp=now-.18,pose_map=recorded.pose_map,
                        arm_pose_mm=recorded.arm_pose_mm)
            if scene is not None:
                send(frames,dict(scene,stamp=now-.4))
                time.sleep(.03)
                assert len(received)==index
            if index==0:
                # A valid frame processed while stop acknowledgement is queued.
                # It may be consumed only once the stop state arrives.
                send(frames,dict(scene,stamp=now-.1))
                time.sleep(.035)
                assert len(received)==index
            dispatch_at = time.monotonic()
            send(state,stop)
            if index==2:
                time.sleep(.035)
                assert len(received)==index
                send(frames,dict(scene,stamp=now-.1))
            until=time.monotonic()+2.
            while len(received)<=index and time.monotonic()<until:
                time.sleep(.005)
            assert len(received)==index+1 and received[-1][1]["kind"]==expected[index],received
            assert received[-1][1]["controller_validation_pending"] is True
            if index==2:
                assert received[-1][1]["preferred_floor_candidate"]["verify_in_firmware"]
            if scene is not None:
                send(frames,dict(scene,stamp=now-.1))
                time.sleep(.04)
                assert len(received)==index+1
            print(json.dumps(dict(dds=job.request_id,kind=expected[index],
                                  stop_message_to_preview_ms=round((received[-1][0]-dispatch_at)*1000,2))),
                  flush=True)
    finally:
        executor.shutdown()
        thread.join()
        probe.destroy_node()
        handoff.destroy_node()
        rclpy.try_shutdown()


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--dds",action="store_true")
    args=parser.parse_args()
    cases=make_cases()
    expected=geometry_replay(cases)
    folded=field_optimization_replay(cases)
    if args.dds:
        dds_replay(cases,expected,folded)
