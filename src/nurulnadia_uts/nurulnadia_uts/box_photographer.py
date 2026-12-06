#!/usr/bin/env python3
"""Node FOTO KOTAK dengan KAMERA KEDUA (/box_camera/image_raw, khusus untuk memotret kotak).
Begitu kamera 2 melihat kotak biru / hijau, ia memotret kotak itu secara real time (satu foto tiap `photo_period`
detik selama kotak masih terlihat). Kamera 1 (/camera/image_raw) tetap dipakai detector + planner, jadi tidak ada
yang berebut kamera. Node ini berdiri sendiri: tidak mengubah detector maupun planner.

Keluaran:
  <save_dir>/blue/*.jpg, <save_dir>/green/*.jpg   foto penuh (*_full) dan potongan kotak (*_crop)
  /detect/box_camera_view  (Image)  siaran langsung kamera 2 + kotak biru/hijau diberi bingkai   -> RViz
  /detect/box_photo_blue   (Image)  foto TERAKHIR kotak biru (potongan)                          -> RViz
  /detect/box_photo_green  (Image)  foto TERAKHIR kotak hijau (potongan)                         -> RViz
  /detect/box_photo        (Image)  foto terakhir (warna apa pun)
  /detect/box_status       (String) JSON event: start / shoot / stop per warna"""
import json
import math
import os

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from . import course
from . import detect_core as dc
from . import photo_core as pcore
from .detector_node import bgr_to_img, img_to_bgr


class BoxPhotographer(Node):
    def __init__(self):
        super().__init__("box_photographer")
        P = self.declare_parameter
        self.image_topic = P("image_topic", "/box_camera/image_raw").value
        self.hfov = math.radians(P("hfov_deg", 103.1).value)
        self.box_h = P("box_height", course.BOX_SIZE[2]).value
        self.min_area = P("min_area", 150).value
        self.min_range = P("photo_min_range", 0.6).value
        self.max_range = P("photo_max_range", 4.0).value
        self.allow_border = P("allow_border", False).value
        save_dir = P("save_dir", "~/nurulnadia_uts/box_photos").value
        self.save_dir = os.path.expanduser(save_dir)
        self.hsv = dict(dc.DEFAULT_HSV)
        for name in dc.DEFAULT_HSV:
            v = list(P("hsv_" + name, []).value)
            if v and len(v) % 6 == 0:
                self.hsv[name] = [(tuple(v[i:i + 3]), tuple(v[i + 3:i + 6])) for i in range(0, len(v), 6)]
        self.trig = pcore.PhotoTrigger(P("photo_period", 0.5).value, int(P("start_frames", 2).value),
                                       P("lost_timeout", 1.0).value, int(P("max_photos", 40).value))
        self.info_topic = P("info_topic", "/box_camera/camera_info").value
        self.K = None
        self.create_subscription(Image, self.image_topic, self.on_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, self.info_topic, self.on_info, qos_profile_sensor_data)
        self.pub_photo = self.create_publisher(Image, "/detect/box_photo", 1)
        self.pub_color = {c: self.create_publisher(Image, "/detect/box_photo_" + c, 1) for c in pcore.BOX_COLORS}
        self.pub_view = self.create_publisher(Image, "/detect/box_camera_view", 1)
        self.pub_status = self.create_publisher(String, "/detect/box_status", 10)
        self.get_logger().info(f"box_photographer siap: kamera 2 ({self.image_topic}) -> foto kotak biru/hijau di {self.save_dir}")

    def on_info(self, m):
        if m.k[0] > 0:
            self.K = (m.k[0], m.k[4], m.k[2], m.k[5])

    def on_image(self, msg):
        try:
            bgr = img_to_bgr(msg)
        except Exception as e:
            self.get_logger().warn(str(e), throttle_duration_sec=5.0)
            return
        K = self.K or dc.intrinsics(msg.width, msg.height, self.hfov)
        t = self.get_clock().now().nanoseconds * 1e-9
        found = pcore.find_boxes(bgr, self.hsv, K, self.box_h, self.min_area, self.min_range, self.max_range,
                                 self.allow_border)
        dets = [d for d, _ in found.values()]
        self.pub_view.publish(bgr_to_img(dc.annotate(bgr, dets, {i: r for i, (_, r) in enumerate(found.values())}),
                                         msg.header))
        for ev in self.trig.update(t, set(found)):
            color = ev["color"]
            if ev["type"] == "shoot":
                det, rng = found[color]
                p_full, _, crop = pcore.save_photo(self.save_dir, bgr, det, rng, ev, t)
                img = bgr_to_img(crop, msg.header)
                self.pub_photo.publish(img)
                self.pub_color[color].publish(img)
                self.get_logger().info(f"FOTO kotak {color} sesi {ev['session']} #{ev['idx']} ({rng:.1f} m) -> {p_full}")
            elif ev["type"] == "start":
                self.get_logger().info(f"kotak {color} terdeteksi -> mulai memotret (sesi {ev['session']})")
            else:
                self.get_logger().info(f"kotak {color} hilang dari pandangan -> sesi {ev['session']} selesai, {ev['idx']} foto")
            s = String()
            s.data = json.dumps({**ev, "t": round(t, 2)})
            self.pub_status.publish(s)


def main():
    rclpy.init()
    rclpy.spin(BoxPhotographer())


if __name__ == "__main__":
    main()
