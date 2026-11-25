"""Run one bounded ROS 2 base trial and record measured motion."""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import time
from tempfile import mkdtemp

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from .path_tracker import angle_error, pose_velocity
from .speed_schedule import AdaptiveTracker, TEST_CEILINGS


def settings():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("straight", "turn", "arc"))
    parser.add_argument("--speed", type=float, help="linear m/s, or angular rad/s in turn mode")
    parser.add_argument("--direction", choices=("cw", "ccw"), default="ccw")
    parser.add_argument("--control-hz", type=int, choices=(20,40), default=40)
    parser.add_argument("--describe", action="store_true")
    args = parser.parse_args()
    default, maximum = {"straight":(.20,.32), "turn":(.60,1.80), "arc":(.18,.24)}[args.mode]
    if args.speed is None:
        args.speed = default
    if not .05 <= args.speed <= maximum:
        parser.error(f"{args.mode} speed must be in [.05, {maximum:.2f}]")
    return args


def route(start, mode, direction):
    x,y,yaw = start
    sign = -1. if direction=="cw" else 1.
    if mode=="turn":
        return [(x,y)], yaw+sign*math.pi/2
    if mode=="straight":
        return [(x,y),(x+math.cos(yaw),y+math.sin(yaw))], yaw
    radius = .70
    points = []
    for step in range(41):
        theta = (math.pi/3)*step/40
        f = radius*math.sin(theta)
        s = sign*radius*(1-math.cos(theta))
        points.append((x+f*math.cos(yaw)-s*math.sin(yaw),
                       y+f*math.sin(yaw)+s*math.cos(yaw)))
    return points, yaw+sign*math.pi/3


def stationary(samples):
    if len(samples)<4:
        return False
    latest = samples[-1]
    window = [row for row in samples if 0 <= latest["received"]-row["received"] <= .55]
    return (len(window)>=4 and window[-1]["received"]-window[0]["received"]>=.32
            and all(math.dist(row["pose"][:2],latest["pose"][:2]) <= .003
                    and abs(angle_error(row["pose"][2],latest["pose"][2])) <= .009
                    for row in window))


class FieldTrial(Node):
    def __init__(self, args, channel, report):
        super().__init__("field_trial", namespace="spark_ros2_score")
        self.args, self.channel, self.report = args, channel,report
        self.samples, self.commands = report["odometry"],report["commands"]
        self.tracker, self.first_zero, self.done = None,None,False
        self.startup, self.last_tick = time.monotonic(),None
        self.create_timer(1./args.control_hz,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))

    def read_feedback(self):
        while True:
            try:
                row = json.loads(self.channel.recv(4096))
            except BlockingIOError:
                return
            if "error" in row:
                raise RuntimeError(row["error"])
            if self.samples and row["stamp"] <= self.samples[-1]["stamp"]:
                continue
            x,y,z,w = row.pop("quaternion")
            heading = math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
            row["pose"] = [*row.pop("xyz"),heading]
            if self.samples:
                previous = self.samples[-1]
                dt = row["stamp"]-previous["stamp"]
                if .015 <= dt <= .25:
                    row["velocity"] = pose_velocity(previous["pose"],row["pose"],dt)
            row.setdefault("velocity",row["twist"])
            self.samples.append(row)

    def command(self, now, v=0., w=0.):
        row = dict(stamp=now,v=v,w=w)
        try:
            self.channel.send(json.dumps(row,allow_nan=False).encode())
        except BlockingIOError:
            if self.tracker is not None:
                raise RuntimeError("底盘接口未及时接收指令")
            return  # The driver may still be starting, with zero motion output.
        self.commands.append(row)

    def tick(self):
        self.read_feedback()
        now = time.monotonic()
        if self.tracker is None:
            self.command(now)
            if not self.samples or not self.samples[-1]["ready"] or not stationary(self.samples):
                if now-self.startup > 16.:
                    raise RuntimeError("未收到连续、停稳的底盘反馈，见 base_driver.log")
                return
            row = self.samples[-1]
            if now-row["received"] > .25:
                raise RuntimeError("起步前里程计停止更新")
            self.origin = row["pose"]
            points,heading = route(self.origin,self.args.mode,self.args.direction)
            speed = dict(TEST_CEILINGS)
            if self.args.mode=="turn":
                speed["angular"] = self.args.speed
            else:
                speed["linear"] = self.args.speed
                if self.args.mode=="straight":
                    speed["angular"] = .65
            self.tracker = AdaptiveTracker(points,heading,.025,.055,speed,
                                           capture_at_goal_tolerance=True)
            self.report.update(origin=self.origin, goal=[*points[-1],heading], started=now)
            self.last_tick = now
            return
        row = self.samples[-1]
        if not row["ready"]:
            raise RuntimeError("底盘指令连接丢失")
        age = now-row["received"]
        if age > .25:
            self.report["feedback_age_s"] = age
            raise RuntimeError(f"里程计超过 250 ms 未更新（{age*1000:.0f} ms）")
        pose = row["pose"]
        if self.first_zero is not None:
            self.command(now)
            if stationary([r for r in self.samples if r["received"]>=self.first_zero]):
                self.done = True
            elif now-self.first_zero > 2.:
                raise RuntimeError("零速指令后未确认停稳")
            return
        if now-self.report["started"] > 32.:
            raise RuntimeError("在限时内未到达实测终点")
        if self.args.mode=="straight":
            dx,dy = pose[0]-self.origin[0],pose[1]-self.origin[1]
            side = abs(-math.sin(self.origin[2])*dx+math.cos(self.origin[2])*dy)
            ahead = math.cos(self.origin[2])*dx+math.sin(self.origin[2])*dy
            inside = side <= .10 and -.05 <= ahead <= 1.08
        else:
            inside = min(math.dist(pose[:2],p) for p in self.tracker.points) <= .10
        if not inside:
            raise RuntimeError("底盘已偏离实测轨迹范围")
        dt = min(.08, now-self.last_tick)
        self.last_tick = now
        v,w = row["velocity"]
        track_pose = (*self.origin[:2],pose[2]) if self.args.mode=="turn" else pose
        send_v,send_w = self.tracker.command(track_pose,w,dt,False,measured_v=v)
        if self.tracker.position_reached and send_v==send_w==0.:
            self.first_zero = now
            self.report.update(zero_command_at=now,pose_at_zero=pose)
        self.command(now,send_v,send_w)

    def finish_report(self):
        if not self.samples or "goal" not in self.report:
            return
        self.report["max_odom_gap_s"] = max(
            (b["received"]-a["received"] for a,b in zip(self.samples,self.samples[1:])), default=0.)
        goal = self.report["goal"]
        latest = self.samples[-1]
        pose = latest["pose"]
        measured = [r["velocity"] for r in self.samples if r["received"]>=self.report["started"]]
        self.report.update(final_pose=pose, xy_error_m=math.dist(pose[:2],goal[:2]),
                           yaw_error_deg=math.degrees(angle_error(goal[2],pose[2])),
                           measured_peak_mps=max((abs(s[0]) for s in measured),default=0.),
                           measured_peak_radps=max((abs(s[1]) for s in measured),default=0.))
        self.report["within_target"] = (self.report["xy_error_m"] <= .025
                                        and abs(self.report["yaw_error_deg"]) <= math.degrees(.055))
        if self.first_zero is not None:
            at_zero = self.report["pose_at_zero"]
            self.report.update(travel_after_zero_m=math.dist(at_zero[:2],pose[:2]),
                               turn_after_zero_deg=math.degrees(angle_error(pose[2],at_zero[2])),
                               settle_time_s=latest["received"]-self.first_zero)


def start_adapter(root, logs, fd):
    # Use a local ROS 1 master for the serial driver and a private inherited socket
    # for the control and odometry link. Do not import ROS 1 in the Jazzy process.
    with socket.socket() as port_socket:
        port_socket.bind(("127.0.0.1",0))
        port = port_socket.getsockname()[1]
    env = {key:os.environ[key] for key in ("HOME","USER","LANG","LC_ALL") if key in os.environ}
    env.update(PATH="/usr/bin:/bin", ROS_HOME=str(logs/"ros1"),
               ROS_MASTER_URI=f"http://127.0.0.1:{port}", ROS_IP="127.0.0.1")
    with (logs/"base_adapter.log").open("w",encoding="utf-8") as handle:
        return subprocess.Popen(
            ["/bin/bash","-c",
             'source /opt/ros/noetic/setup.bash && source /home/spark/spark_noetic/devel/setup.bash && '
             'exec /usr/bin/python3 -B "$@"',
             "base_adapter",str(root/"tools/noetic_base_adapter.py"),str(fd)],
            pass_fds=(fd,),cwd=logs,env=env,stdout=handle,stderr=subprocess.STDOUT,
            start_new_session=True)


def main():
    args = settings()
    print(json.dumps(vars(args),ensure_ascii=False),flush=True)
    if args.describe:
        return 0
    print("收臂并拔掉充电线，在空场留出至少 2 m 的行驶和停车空间。",flush=True)
    if input("按一次 Enter 开始真机底盘实测，Ctrl+C 停止。") != "":
        return 1
    root = Path(os.environ["SPARK_ROS2_CANDIDATE"])
    reports = root/"reports"
    reports.mkdir(exist_ok=True)
    logs = Path(mkdtemp(prefix=f"field_{args.mode}.",dir=reports))
    print(f"实测报告目录 {logs}",flush=True)
    report = dict(settings=vars(args),outcome="failed",odometry=[],commands=[])

    def interrupt(*_):
        raise KeyboardInterrupt

    for sig in (signal.SIGTERM,signal.SIGHUP):
        signal.signal(sig,interrupt)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node, process = None,None
    channel,peer = socket.socketpair(socket.AF_UNIX,socket.SOCK_DGRAM)
    with channel,peer:
        channel.setblocking(False)
        try:
            process = start_adapter(root,logs,peer.fileno())
            peer.close()
            node = FieldTrial(args,channel,report)
            while not node.done:
                rclpy.spin_once(node,timeout_sec=.10)
                if process.poll() is not None:
                    node.read_feedback()
                    raise RuntimeError("底盘接口退出，见 base_adapter.log")
            report["outcome"] = "stopped"
        except KeyboardInterrupt:
            report["outcome"] = "interrupted"
        except (RuntimeError,OSError,ValueError) as error:
            report["error"] = str(error)
        finally:
            if process is not None and process.poll() is None:
                try:
                    channel.send(b'{"close":true}')
                except OSError:
                    pass  # The child sends zero on a lost command stream.
                try:
                    process.wait(timeout=10.)
                except subprocess.TimeoutExpired:
                    process.terminate()
                    process.wait(timeout=10.)
            if node is not None:
                node.finish_report()
                node.destroy_node()
            rclpy.try_shutdown()
            (logs/"result.json").write_text(json.dumps(report,ensure_ascii=False,indent=2)+"\n",encoding="utf-8")
    print(json.dumps({k:v for k,v in report.items() if k not in ("odometry","commands")},
                     ensure_ascii=False,indent=2),flush=True)
    return 0 if report["outcome"]=="stopped" else 1


if __name__=="__main__":
    raise SystemExit(main())
