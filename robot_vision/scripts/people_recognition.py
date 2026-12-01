#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""仿真人物识别：Haar 检测，ORB 对照相册，深度点投影到 map，并判断站立或行走。"""
import glob
import math
import os

import cv2
import numpy as np
import rospy
import tf2_ros
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
import message_filters


class PersonTrack(object):
    def __init__(self):
        self.samples = []
        self.walk_votes = 0
        self.last_seen = 0.0

    def push(self, stamp, x, y, z, window):
        self.last_seen = stamp
        self.samples.append((stamp, x, y, z))
        self.samples = [item for item in self.samples if stamp - item[0] <= window]

    def action(self, disp_thresh, min_samples, vote_need):
        if len(self.samples) < min_samples:
            return "standing"
        x0, y0 = self.samples[0][1], self.samples[0][2]
        x1, y1 = self.samples[-1][1], self.samples[-1][2]
        if math.hypot(x1 - x0, y1 - y0) >= disp_thresh:
            self.walk_votes += 1
        else:
            self.walk_votes = 0
        if self.walk_votes >= vote_need:
            return "walking"
        return "standing"


class PeopleRecognition(object):
    def __init__(self):
        self.bridge = CvBridge()
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.camera_info = None
        self.tracks = {}
        self.marker_count = 0

        cascade_1 = rospy.get_param("~cascade_1", "")
        cascade_2 = rospy.get_param("~cascade_2", "")
        self.cascade_1 = cv2.CascadeClassifier(cascade_1) if cascade_1 else None
        self.cascade_2 = cv2.CascadeClassifier(cascade_2) if cascade_2 else None
        self.haar_scale = float(rospy.get_param("~haar_scale_factor", 1.1))
        self.haar_neighbors = int(rospy.get_param("~haar_min_neighbors", 3))
        self.haar_min = int(rospy.get_param("~haar_min_size", 30))
        self.haar_max = int(rospy.get_param("~haar_max_size", 400))

        self.orb = cv2.ORB_create(nfeatures=800)
        self.orb_ratio = float(rospy.get_param("~orb_ratio", 0.75))
        self.orb_min_good = int(rospy.get_param("~orb_min_good", 8))
        self.match_score_min = float(rospy.get_param("~match_score_min", 0.08))
        self.template_threshold = float(rospy.get_param("~template_threshold", 0.45))
        self.walk_disp = float(rospy.get_param("~walk_disp_m", 0.18))
        self.walk_window = float(rospy.get_param("~walk_window_sec", 1.2))
        self.walk_min_samples = int(rospy.get_param("~walk_min_samples", 4))
        self.walk_votes = int(rospy.get_param("~walk_votes", 3))
        self.target_frame = rospy.get_param("~target_frame", "map")

        self.gallery = []
        self.templates = []
        self._load_gallery(rospy.get_param("~gallery_dir", ""))

        self.image_pub = rospy.Publisher("~image", Image, queue_size=1)
        self.marker_pub = rospy.Publisher("~markers", MarkerArray, queue_size=1)
        self.result_pub = rospy.Publisher("~result", String, queue_size=1)

        rgb_topic = rospy.get_param("~rgb_topic", "/camera/rgb/image_rect_color")
        depth_topic = rospy.get_param("~depth_topic", "/camera/depth/image_raw")
        info_topic = rospy.get_param("~camera_info_topic", "/camera/rgb/camera_info")
        rospy.Subscriber(info_topic, CameraInfo, self.info_cb, queue_size=1)
        rgb_sub = message_filters.Subscriber(rgb_topic, Image)
        depth_sub = message_filters.Subscriber(depth_topic, Image)
        sync = message_filters.ApproximateTimeSynchronizer(
            [rgb_sub, depth_sub], queue_size=5, slop=0.08)
        sync.registerCallback(self.synced_cb)
        rospy.loginfo("people_recognition subscribed to %s and %s", rgb_topic, depth_topic)

    def _load_gallery(self, gallery_dir):
        if not gallery_dir or not os.path.isdir(gallery_dir):
            rospy.logerr("人脸相册不存在: %s", gallery_dir)
            return
        for name in sorted(os.listdir(gallery_dir)):
            folder = os.path.join(gallery_dir, name)
            if not os.path.isdir(folder):
                continue
            images = sorted(glob.glob(os.path.join(folder, "*.png")))
            front = os.path.join(folder, "front.png")
            template_path = front if os.path.isfile(front) else (images[0] if images else "")
            if template_path:
                gray = cv2.imread(template_path, cv2.IMREAD_GRAYSCALE)
                if gray is not None:
                    self.templates.append((name, gray))
            kept = 0
            for path in images:
                gray = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
                if gray is None:
                    continue
                _keypoints, descriptors = self.orb.detectAndCompute(gray, None)
                if descriptors is not None and len(descriptors) >= 2:
                    self.gallery.append((name, descriptors))
                    kept += 1
            rospy.loginfo("相册 %s: %d 张可用", name, kept)

    def info_cb(self, msg):
        self.camera_info = msg

    def synced_cb(self, rgb_msg, depth_msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(rgb_msg, "bgr8")
            depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding="passthrough")
        except CvBridgeError as exc:
            rospy.logwarn_throttle(2.0, "图像转换失败: %s", exc)
            return

        raw_gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        boxes = self._detect_boxes(cv2.equalizeHist(raw_gray), raw_gray)
        stamp = rgb_msg.header.stamp.to_sec()
        people = []
        seen = set()

        for x, y, w, h in boxes:
            crop = frame[y:y + h, x:x + w]
            if crop.size == 0:
                continue
            name, score = self.match_crop(crop)
            u = x + w / 2.0
            v = y + h / 2.0
            map_point = self._project(depth, depth_msg, u, v)
            action = ""
            if name and map_point is not None:
                track = self.tracks.setdefault(name, PersonTrack())
                track.push(stamp, map_point.point.x, map_point.point.y, map_point.point.z, self.walk_window)
                action = track.action(self.walk_disp, self.walk_min_samples, self.walk_votes)
                seen.add(name)
            people.append((name, score, action, x, y, w, h, map_point))
            color = (0, 220, 0) if name else (0, 220, 220)
            cv2.rectangle(frame, (x, y), (x + w, y + h), color, 2)
            if action == "walking":
                label = "walk"
            elif action == "standing":
                label = "stand"
            elif name:
                label = "matched"
            else:
                label = "unknown"
            cv2.putText(frame, "%s %.2f" % (label, score), (x, max(0, y - 8)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_AA)

        self._drop_stale_tracks(stamp, seen)
        self._publish_markers(people, rgb_msg.header.stamp)
        self._publish_result(people)
        try:
            self.image_pub.publish(self.bridge.cv2_to_imgmsg(frame, "bgr8"))
        except CvBridgeError as exc:
            rospy.logwarn_throttle(2.0, "结果图发布失败: %s", exc)

    def _detect_boxes(self, equalized, raw_gray):
        haar_boxes = []
        for face in self._haar(equalized):
            haar_boxes.append((int(face[0]), int(face[1]), int(face[2]), int(face[3])))
        boxes = list(haar_boxes)
        for box in self._template_boxes(raw_gray):
            if all(self._iou(box, kept) < 0.3 for kept in boxes):
                boxes.append(box)
        return boxes

    def _haar(self, gray):
        min_size = (self.haar_min, self.haar_min)
        max_size = (max(self.haar_max, self.haar_min), max(self.haar_max, self.haar_min))
        faces = ()
        if self.cascade_1 is not None and not self.cascade_1.empty():
            faces = self.cascade_1.detectMultiScale(
                gray, self.haar_scale, self.haar_neighbors, cv2.CASCADE_SCALE_IMAGE, min_size, max_size)
        if len(faces) == 0 and self.cascade_2 is not None and not self.cascade_2.empty():
            faces = self.cascade_2.detectMultiScale(
                gray, self.haar_scale, self.haar_neighbors, cv2.CASCADE_SCALE_IMAGE, min_size, max_size)
        return faces

    def _template_boxes(self, gray):
        found = []
        for _name, templ in self.templates:
            for scale in (0.28, 0.40, 0.55, 0.75):
                tw = int(templ.shape[1] * scale)
                th = int(templ.shape[0] * scale)
                if tw < 28 or th < 28 or tw >= gray.shape[1] or th >= gray.shape[0]:
                    continue
                resized = cv2.resize(templ, (tw, th), interpolation=cv2.INTER_AREA)
                result = cv2.matchTemplate(gray, resized, cv2.TM_CCOEFF_NORMED)
                _min_val, max_val, _min_loc, max_loc = cv2.minMaxLoc(result)
                if max_val >= self.template_threshold:
                    found.append((max_loc[0], max_loc[1], tw, th, max_val))
        found.sort(key=lambda item: item[4], reverse=True)
        kept = []
        for box in found:
            rect = box[:4]
            if all(self._iou(rect, old) < 0.4 for old in kept):
                kept.append(rect)
            if len(kept) >= 5:
                break
        return kept

    def match_crop(self, bgr):
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        _keypoints, descriptors = self.orb.detectAndCompute(gray, None)
        if descriptors is None or len(descriptors) < 2 or not self.gallery:
            return None, 0.0
        matcher = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=False)
        scores = {}
        for name, gallery_des in self.gallery:
            try:
                pairs = matcher.knnMatch(descriptors, gallery_des, k=2)
            except cv2.error:
                continue
            good = 0
            for pair in pairs:
                if len(pair) < 2:
                    continue
                first, second = pair
                if first.distance < self.orb_ratio * second.distance:
                    good += 1
            if good > scores.get(name, 0):
                scores[name] = good
        if not scores:
            return None, 0.0
        ranked = sorted(scores.items(), key=lambda item: item[1], reverse=True)
        best_name, best_good = ranked[0]
        score = float(best_good) / float(len(descriptors))
        if best_good < self.orb_min_good or score < self.match_score_min:
            return None, score
        if len(ranked) > 1 and ranked[1][1] > 0.8 * best_good:
            return None, score
        return best_name, score

    def _project(self, depth, depth_msg, u, v):
        if self.camera_info is None:
            return None
        z = self._depth_at(depth, u, v)
        if z is None:
            return None
        fx = self.camera_info.K[0]
        fy = self.camera_info.K[4]
        cx = self.camera_info.K[2]
        cy = self.camera_info.K[5]
        if fx == 0.0 or fy == 0.0:
            return None
        point = PointStamped()
        point.header = depth_msg.header
        if not point.header.frame_id:
            point.header.frame_id = "camera_rgb_optical_frame"
        point.point.x = (u - cx) * z / fx
        point.point.y = (v - cy) * z / fy
        point.point.z = z
        try:
            return self.tf_buffer.transform(point, self.target_frame, rospy.Duration(0.05))
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as exc:
            rospy.logwarn_throttle(2.0, "投影到 %s 失败: %s", self.target_frame, exc)
            return None

    def _depth_at(self, depth, u, v):
        height, width = depth.shape[:2]
        u = int(np.clip(u, 0, width - 1))
        v = int(np.clip(v, 0, height - 1))
        window = depth[max(0, v - 2):v + 3, max(0, u - 2):u + 3].astype(np.float32)
        values = window.reshape(-1)
        values = values[np.isfinite(values)]
        values = values[values > 0.05]
        if values.size == 0:
            return None
        meters = float(np.median(values))
        if depth.dtype == np.uint16:
            meters = meters / 1000.0
        if meters > 8.0:
            return None
        return meters

    def _drop_stale_tracks(self, stamp, seen):
        stale = [name for name, track in self.tracks.items()
                 if name not in seen and stamp - track.last_seen > 2.0]
        for name in stale:
            del self.tracks[name]

    def _publish_markers(self, people, stamp):
        markers = MarkerArray()
        used = 0
        for name, score, action, _x, _y, _w, _h, map_point in people:
            if map_point is None:
                continue
            marker = Marker()
            marker.header.frame_id = self.target_frame
            marker.header.stamp = stamp
            marker.ns = "people"
            marker.id = used
            marker.type = Marker.TEXT_VIEW_FACING
            marker.action = Marker.ADD
            marker.pose.position = map_point.point
            marker.pose.position.z += 0.25
            marker.pose.orientation.w = 1.0
            marker.scale.z = 0.22
            marker.color.a = 1.0
            marker.lifetime = rospy.Duration(0.6)
            if name:
                action_text = "行走" if action == "walking" else "站立"
                marker.text = "%s %s %.2f" % (name, action_text, score)
                marker.color.r = 0.1
                marker.color.g = 0.9
                marker.color.b = 0.2
            else:
                marker.text = "未知"
                marker.color.r = 0.95
                marker.color.g = 0.85
                marker.color.b = 0.1
            markers.markers.append(marker)
            used += 1
        for index in range(used, self.marker_count):
            marker = Marker()
            marker.header.frame_id = self.target_frame
            marker.header.stamp = stamp
            marker.ns = "people"
            marker.id = index
            marker.action = Marker.DELETE
            markers.markers.append(marker)
        self.marker_count = used
        self.marker_pub.publish(markers)

    def _publish_result(self, people):
        lines = []
        for name, score, action, _x, _y, _w, _h, map_point in people:
            if map_point is None:
                continue
            if name:
                lines.append("%s,%s,%.2f,%.2f,%.2f,%.2f" % (
                    name, "行走" if action == "walking" else "站立", score,
                    map_point.point.x, map_point.point.y, map_point.point.z))
            else:
                lines.append("未知,,%.2f,%.2f,%.2f,%.2f" % (
                    score, map_point.point.x, map_point.point.y, map_point.point.z))
        self.result_pub.publish(String(data="\n".join(lines)))

    @staticmethod
    def _iou(a, b):
        ax, ay, aw, ah = a
        bx, by, bw, bh = b
        x1 = max(ax, bx)
        y1 = max(ay, by)
        x2 = min(ax + aw, bx + bw)
        y2 = min(ay + ah, by + bh)
        inter = max(0, x2 - x1) * max(0, y2 - y1)
        union = aw * ah + bw * bh - inter
        if union <= 0:
            return 0.0
        return float(inter) / float(union)


if __name__ == "__main__":
    rospy.init_node("people_recognition")
    PeopleRecognition()
    rospy.spin()
