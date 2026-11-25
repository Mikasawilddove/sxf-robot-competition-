#!/usr/bin/env python3
"""Temporary read-only LAN preview of the ROS map; never publishes commands."""
import argparse
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import rospy
import tf2_ros
from nav_msgs.msg import OccupancyGrid


class MapState:
    def __init__(self):
        self.lock = threading.Lock()
        self.message = None
        self.updated_at = 0.0
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer)
        self.subscriber = rospy.Subscriber('/map', OccupancyGrid, self.update, queue_size=1)

    def update(self, msg):
        with self.lock:
            self.message = msg
            self.updated_at = time.monotonic()

    def image(self):
        with self.lock:
            msg = self.message
            age = time.monotonic() - self.updated_at
        if msg is None or age > 6.0:
            return None
        h, w = msg.info.height, msg.info.width
        values = np.asarray(msg.data, dtype=np.int16).reshape(h, w)
        pixels = np.full((h, w), 155, dtype=np.uint8)
        pixels[values == 0] = 255
        pixels[values >= 65] = 0
        image = cv2.cvtColor(np.flipud(pixels), cv2.COLOR_GRAY2BGR)
        try:
            transform = self.buffer.lookup_transform(msg.header.frame_id, 'base_footprint', rospy.Time(0), rospy.Duration(.2))
            t, q = transform.transform.translation, transform.transform.rotation
            res, origin = msg.info.resolution, msg.info.origin.position
            px = int((t.x - origin.x) / res)
            py = h - 1 - int((t.y - origin.y) / res)
            yaw = np.arctan2(2 * (q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
            end = (int(px + 12*np.cos(yaw)), int(py - 12*np.sin(yaw)))
            cv2.circle(image, (px, py), 4, (0, 0, 255), -1)
            cv2.arrowedLine(image, (px, py), end, (0, 0, 255), 2, tipLength=.35)
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            pass
        # Show the explored region at a useful size on small competition maps.
        known_y, known_x = np.nonzero(values >= 0)
        if len(known_x):
            margin = 20
            left = max(0, int(known_x.min()) - margin)
            right = min(w, int(known_x.max()) + margin + 1)
            top = max(0, h - 1 - int(known_y.max()) - margin)
            bottom = min(h, h - int(known_y.min()) + margin)
            image = image[top:bottom, left:right]
        ok, data = cv2.imencode('.png', image)
        return data.tobytes() if ok else None


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--host', default='10.42.0.1')
    parser.add_argument('--port', type=int, default=8770)
    parser.add_argument('--token', required=True)
    args = parser.parse_args()
    rospy.init_node('suat_mapping_preview', disable_signals=True)
    state = MapState()
    prefix = '/' + args.token + '/'

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            path = self.path.split('?', 1)[0]
            if path == prefix:
                content = ('<!doctype html><html><meta charset="utf-8"><title>建图预览</title>'
                           '<body style="font-family:sans-serif"><h2>实时建图（只读）</h2>'
                           '<p>白：已扫描空地；黑：障碍；灰：未知；红箭头：机器人位置及朝向。</p>'
                           '<p id="status">等待地图...</p><img id="map" style="width:min(90vw,768px);image-rendering:pixelated">'
                           '<script>const img=document.getElementById("map"), status=document.getElementById("status"); '
                           'img.onload=()=>{img.style.display="block";status.textContent="地图正在更新"}; '
                           'img.onerror=()=>{img.style.display="none";status.textContent="地图未更新，请停止遥控并检查建图节点"}; '
                           'function update(){img.src="map.png?"+Date.now()} '
                           'update();setInterval(update,1000)</script></body></html>').encode()
                kind = 'text/html; charset=utf-8'
            elif path == prefix + 'map.png':
                content, kind = state.image(), 'image/png'
                if content is None:
                    self.send_error(503, 'Map not yet available')
                    return
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header('Content-Type', kind)
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(content)))
            self.end_headers()
            self.wfile.write(content)

        def log_message(self, format, *args):
            pass

    ThreadingHTTPServer((args.host, args.port), Handler).serve_forever()


if __name__ == '__main__':
    main()
