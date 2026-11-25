"""Draw what the current mission observed, on the frame it actually used."""
from threading import Condition, Thread

import cv2
import numpy as np
import rospy
from sensor_msgs.msg import Image


COLORS = {'banana': (0, 220, 255), 'clock': (255, 180, 0),
          'teddybear': (0, 220, 0), 'cake': (255, 0, 255)}
WHITE = (240, 240, 240)
AMBER = (0, 180, 255)


class MissionOverlay:
    def __init__(self, name, bridge, draw, *, latest_only=False):
        self.publisher = rospy.Publisher('/suat/mission/debug/' + name, Image, queue_size=1)
        self.bridge, self.draw = bridge, draw
        self.updates = Condition() if latest_only else None
        self.pending = None
        if self.updates is not None:
            Thread(target=self.render_latest,daemon=True).start()

    def render(self, msg, image, *args, save=None):
        if self.updates is not None and save is None:
            if self.publisher.get_num_connections() > 0:
                with self.updates:
                    self.pending = (msg,image,*args)
                    self.updates.notify()
            return
        self.draw_frame(msg,image,*args,save=save)

    def render_latest(self):
        while not rospy.is_shutdown():
            with self.updates:
                if self.pending is None:
                    self.updates.wait(.25)
                frame,self.pending = self.pending,None
            if frame is not None:
                self.draw_frame(*frame)

    def draw_frame(self, msg, image, *args, save=None):
        # The display is optional and cannot fail an observation or a mission.
        try:
            connected = self.publisher.get_num_connections() > 0
            if not connected and save is None:
                return
            annotated = image.copy()
            self.draw(annotated, *args)
            if connected:
                output = self.bridge.cv2_to_imgmsg(annotated, 'bgr8')
                output.header = msg.header
                self.publisher.publish(output)
            if save is not None and not cv2.imwrite(str(save), annotated):
                rospy.logwarn('Could not save mission overlay %s', save)
        except Exception as exc:
            rospy.logwarn_throttle(5., 'Mission overlay unavailable: %s', exc)


def text(image, label, origin, color=WHITE, scale=.43):
    x, y = origin
    width = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, scale, 1)[0][0]
    x = max(2, min(int(x), image.shape[1] - width - 4))
    y = max(13, min(int(y), image.shape[0] - 4))
    cv2.putText(image, label, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale,
                (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(image, label, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale,
                color, 1, cv2.LINE_AA)


def polygon(image, corners, color):
    points = np.rint(corners).astype(np.int32)
    cv2.polylines(image, [points], True, color, 2, cv2.LINE_AA)
    return int(points[:, 0].min()), int(points[:, 1].min())


def draw_board(image, detections, status, mapping):
    for d in detections:
        color = COLORS.get(d.label, WHITE)
        left, top = d.x - d.width / 2, d.y - d.height / 2
        right, bottom = d.x + d.width / 2, d.y + d.height / 2
        corners = [(left, top), (right, top), (right, bottom), (left, bottom)]
        x, y = polygon(image, corners, color)
        zone = mapping.get(d.label)
        text(image, '%s %.2f%s' % (d.label, d.score, ' -> ' + zone if zone else ''), (x, y - 4), color)
    text(image, 'BOARD | ' + status, (7, 18))


def draw_scene(image, active, diagnostics, accepted, tool, hand, placement, target_top, floor, error=''):
    for d, box, obj, reason in diagnostics:
        color = COLORS.get(d.label, WHITE)
        left, top, right, bottom = (int(round(v)) for v in box)
        cv2.rectangle(image, (left, top), (right, bottom), color, 2)
        state = reason
        if obj is not None:
            surface = obj['surface']
            xyz = surface['arm_xyz_mm']
            state = ('published' if obj['object_id'] in accepted else
                     'warming %d/3' % obj['support_frames'])
            if not obj['graspable']:
                state += ' blocked'
            text(image, '%s | arm %.0f %.0f %.0f mm' % (obj['object_id'], *xyz),
                 (left, bottom + 14), color)
            if floor is not None:
                text(image, 'height %.0f mm | margin %.0f mm' %
                     (xyz[2] - floor, surface['edge_margin_mm']), (left, bottom + 29), color)
        text(image, '%s %.2f | %s' % (d.label, d.score, state), (left, top - 4), color)
    if tool.get('pixel') is not None:
        tool_pixel = tuple(int(round(value)) for value in tool['pixel'])
        cv2.drawMarker(image, tool_pixel, WHITE, cv2.MARKER_CROSS, 15, 2)
        text(image, 'Arm marker', (tool_pixel[0] + 9, tool_pixel[1]))
    text(image, 'GRASP | %s | target %s | %d published' %
         (active.get('phase') or 'waiting', active.get('label') or '-', len(accepted)), (7, 18))
    text(image, 'Tool %s | Hold %s | Top %s | Place %s' %
         (tool.get('state', '-'), hand.get('state', '-'), (target_top or {}).get('state', '-'),
          (placement or {}).get('zone', '-')), (7, 35))
    reason = error or (target_top or {}).get('reason')
    if reason:
        text(image, reason, (7, image.shape[0] - 29), AMBER)
