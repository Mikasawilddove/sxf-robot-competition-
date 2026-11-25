"""Record three stationary RGB-D and lidar frames at a central-array station."""

import argparse
import json
import math
from pathlib import Path
import tempfile
import threading

import cv2
from cv_bridge import CvBridge
import message_filters
from nav_msgs.msg import Odometry
import rospy
from sensor_msgs.msg import CameraInfo, Image, LaserScan
import tf2_ros


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('station', choices=tuple('Sorting_' + side for side in 'WNES'))
    parser.add_argument('--output', type=Path, default=Path(__file__).resolve().parent)
    args = parser.parse_args()
    ready = threading.Event()
    samples = []
    scans = []
    rospy.init_node('suat_stopped_pickup_capture', anonymous=True)
    buffer = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(buffer)
    first_odom = rospy.wait_for_message('/odom', Odometry, timeout=4.)

    def stopped(message):
        v = message.twist.twist
        return math.hypot(v.linear.x,v.linear.y)<.015 and abs(v.angular.z)<.03

    if not stopped(first_odom):
        raise ValueError('base is moving')
    # AMCL timestamps map->odom slightly ahead of wall time.
    rospy.sleep(1.8)

    def scan_received(scan):
        scans.append(scan)
        del scans[:-30]

    def frame_received(color, depth, info):
        if not scans or ready.is_set():
            return
        when = color.header.stamp.to_sec()
        scan = min(scans[:], key=lambda m: abs(m.header.stamp.to_sec() - when))
        if abs(scan.header.stamp.to_sec() - when) > .19:
            return
        if samples and when < samples[-1][0].header.stamp.to_sec() + .4:
            return
        samples.append((color, depth, info, scan))
        if len(samples) >= 3:
            ready.set()

    rospy.Subscriber('/scan', LaserScan, scan_received, queue_size=5)
    subscribers = [
        message_filters.Subscriber('/camera/color/image_raw', Image),
        message_filters.Subscriber('/camera/aligned_depth_to_color/image_raw', Image),
        message_filters.Subscriber('/camera/color/camera_info', CameraInfo),
    ]
    sync = message_filters.ApproximateTimeSynchronizer(subscribers, 12, .035)
    sync.registerCallback(frame_received)
    if not ready.wait(13):
        raise RuntimeError('RGB-D and lidar did not supply three synchronized snapshots')
    last_odom = rospy.wait_for_message('/odom', Odometry, timeout=2.)
    delta = [getattr(last_odom.pose.pose.position, axis)-getattr(first_odom.pose.pose.position, axis)
             for axis in ('x','y')]
    p, q = first_odom.pose.pose.orientation, last_odom.pose.pose.orientation
    dot = p.x*q.x + p.y*q.y + p.z*q.z + p.w*q.w
    if (not stopped(last_odom) or math.hypot(*delta)>.004 or abs(dot)<math.cos(.01/2)):
        raise ValueError('base changed pose during capture')

    def transform(relative_to, frame, stamp):
        tf = buffer.lookup_transform(relative_to,frame,stamp,rospy.Duration(.7))
        p, q = tf.transform.translation, tf.transform.rotation
        return dict(translation_m=[p.x,p.y,p.z], quaternion_xyzw=[q.x,q.y,q.z,q.w],
                    source_frame=frame, target_frame=relative_to, stamp_ros=tf.header.stamp.to_sec())

    transforms = [(transform('map','base_footprint',color.header.stamp),
                   transform('map',color.header.frame_id,color.header.stamp),
                   transform('base_footprint',scan.header.frame_id,scan.header.stamp))
                  for color, _, _, scan in samples]
    directory = Path(tempfile.mkdtemp(prefix=args.station + '_',dir=str(args.output)))

    bridge = CvBridge()
    metadata = []
    for i, (color, depth, info, scan) in enumerate(samples[:3]):
        image = bridge.imgmsg_to_cv2(color, 'bgr8')
        mm = bridge.imgmsg_to_cv2(depth, 'passthrough')
        if depth.encoding != '16UC1' or image.shape[:2] != mm.shape:
            raise ValueError('expected aligned 16-bit millimetre depth')
        if not cv2.imwrite(str(directory / f'color_{i}.png'), image):
            raise RuntimeError('failed to save color')
        if not cv2.imwrite(str(directory / f'depth_{i}.png'), mm):
            raise RuntimeError('failed to save depth')
        base_tf, camera_tf, laser_tf = transforms[i]
        metadata.append(dict(station=args.station, color_stamp=color.header.stamp.to_sec(),
            depth_stamp=depth.header.stamp.to_sec(), scan_stamp=scan.header.stamp.to_sec(),
            frame=scan.header.frame_id, camera_k=list(info.K), depth_encoding=depth.encoding,
            camera_frame=color.header.frame_id, camera_distortion=list(info.D),
            angles=[scan.angle_min, scan.angle_increment], limits=[scan.range_min, scan.range_max],
            map_from_base=base_tf, map_from_camera=camera_tf, base_from_laser=laser_tf,
            odometry_confirmed_stopped=True,
            ranges=[value if math.isfinite(value) else None for value in scan.ranges]))
    (directory / 'frames.json').write_text(json.dumps(metadata,indent=2)+'\n', encoding='utf-8')
    print('CAPTURED=3', directory, flush=True)


if __name__ == '__main__':
    main()
