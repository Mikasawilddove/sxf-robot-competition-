"""Bridge one local ROS 2 field trial to the existing Noetic base driver."""
import json
from math import isfinite
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rosgraph
import rospy


def send(channel, message):
    try:
        channel.send(json.dumps(message, allow_nan=False).encode())
    except BlockingIOError:
        pass  # Preserve the stamp so a backed-up stream cannot look current.


def run(channel):
    device = "/dev/sparkBase"
    if not Path(device).is_char_device():
        raise RuntimeError("底盘设备 /dev/sparkBase 不存在")
    owner = subprocess.run(["fuser", device], capture_output=True)
    if owner.returncode != 1 or owner.stdout.strip() or owner.stderr.strip():
        raise RuntimeError("底盘串口正被占用或无法核对占用状态")
    if rosgraph.is_master_online():
        raise RuntimeError("实测专用 ROS 1 端口已被占用")
    with open("base_driver.log", "w") as log:
        driver = subprocess.Popen(
            ["roslaunch", "spark_base", "spark_base.launch", "serialport:="+device],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    pub = None
    last_sample = None
    try:
        end = time.monotonic()+12.
        while not rosgraph.is_master_online() and driver.poll() is None and time.monotonic() < end:
            time.sleep(.05)
        if driver.poll() is not None or not rosgraph.is_master_online():
            raise RuntimeError("底盘驱动启动失败，见 base_driver.log")
        rospy.init_node("spark_ros2_base_adapter", disable_signals=True)
        pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1, tcp_nodelay=True)

        def relay(message):
            nonlocal last_sample
            pose = message.pose.pose
            p, q = pose.position, pose.orientation
            twist = message.twist.twist
            if not all(isfinite(x) for x in (p.x,p.y,q.x,q.y,q.z,q.w,twist.linear.x,twist.angular.z)):
                return
            now = time.monotonic()
            if last_sample is not None and now-last_sample > .20:
                print(f"driver odometry gap {now-last_sample:.3f}s at {now:.6f}",flush=True)
            last_sample = now
            send(channel, {"received":now, "stamp":message.header.stamp.to_sec(),
                           "xyz":[p.x,p.y], "quaternion":[q.x,q.y,q.z,q.w],
                           "twist":[twist.linear.x,twist.angular.z],
                           "ready":pub.get_num_connections()==1})

        subscriber = rospy.Subscriber("/odom", Odometry, relay, queue_size=1, tcp_nodelay=True)
        last = time.monotonic()
        next_publish = last
        previous_moving = False
        pending = None
        while not rospy.is_shutdown() and driver.poll() is None:
            now = time.monotonic()
            try:
                while True:
                    entry = json.loads(channel.recv(1024))
                    if entry.get("close") is True:
                        return
                    if 0. <= time.monotonic()-entry["stamp"] <= .15:
                        pending = entry
                        last = now
            except BlockingIOError:
                pass
            msg = Twist()
            if pending is not None and now-pending["stamp"] <= .18 and pub.get_num_connections()==1:
                v,w = pending["v"],pending["w"]
                if 0. <= v <= .32 and abs(w) <= 1.8:
                    msg.linear.x,msg.angular.z = v,w
            moving = bool(msg.linear.x or msg.angular.z)
            # The proven Noetic speed test writes at 20 Hz. Keep the fast ROS 2
            # scheduler independent of serial write rate; never delay a stop.
            if now >= next_publish or (previous_moving and not moving):
                pub.publish(msg)
                next_publish = now+.05
                previous_moving = moving
            if now-last > 1.:
                raise RuntimeError("ROS 2 控制指令超时，底盘已发零速")
            time.sleep(.005)
        raise RuntimeError("底盘驱动退出，见 base_driver.log")
    finally:
        if pub is not None:
            for _ in range(12):
                pub.publish(Twist())
                time.sleep(.025)
            rospy.signal_shutdown("base trial ended")
        if driver.poll() is None:
            driver.send_signal(signal.SIGINT)
            try:
                driver.wait(timeout=6)
            except subprocess.TimeoutExpired:
                driver.terminate()
                driver.wait(timeout=3)


def main():
    def stop(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, stop)
    with socket.socket(fileno=int(sys.argv[1])) as channel:
        channel.setblocking(False)
        try:
            run(channel)
        except KeyboardInterrupt:
            return
        except (RuntimeError, OSError, ValueError, rospy.ROSException) as error:
            send(channel, {"error":str(error)})
            raise


if __name__ == "__main__":
    main()
