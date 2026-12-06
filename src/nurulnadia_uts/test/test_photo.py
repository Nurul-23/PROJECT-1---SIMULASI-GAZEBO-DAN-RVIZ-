"""Tes tanpa ROS untuk fitur foto kotak biru/hijau. Jalankan:  python3 test/test_photo.py"""
import os, sys, tempfile, glob
import cv2, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from nurulnadia_uts import detect_core as dc, photo_core as pc

K = dc.intrinsics(640, 480, 1.8)


def scene(blue=None, green=None, ball=True):
    """blue/green = x kiri kotak (digeser tiap frame supaya terlihat 'bergerak'); None = tidak ada."""
    img = np.zeros((480, 640, 3), np.uint8)
    img[:] = (230, 217, 204); img[230:] = (51, 84, 122)
    if ball:
        cv2.circle(img, (320, 330), 14, (230, 80, 25), -1)                      # bola biru: BUKAN kotak
    if blue is not None:
        cv2.rectangle(img, (blue, 240), (blue + 100, 340), (230, 80, 25), -1)   # kotak biru
    if green is not None:
        cv2.rectangle(img, (green, 200), (green + 70, 280), (76, 178, 51), -1)  # kotak hijau 'bgreen'
    return img


def find(img):
    return pc.find_boxes(img, dc.DEFAULT_HSV, K, 0.5, 150, 0.6, 4.0)


def test_find():
    assert set(find(scene(blue=490))) == {"blue"}
    assert set(find(scene(green=40))) == {"green"}
    assert set(find(scene(blue=490, green=40))) == {"blue", "green"}
    assert find(scene()) == {}                                  # bola biru saja -> tidak difoto
    assert find(scene(blue=560)) == {}                          # menyentuh tepi frame -> ditunda
    far = scene(blue=None)
    cv2.rectangle(far, (300, 250), (310, 260), (230, 80, 25), -1)   # terlalu kecil/jauh
    assert find(far) == {}
    print("find_boxes: biru & hijau terdeteksi, bola biru / kotak di tepi / terlalu jauh diabaikan")


def test_trigger_realtime():
    tr = pc.PhotoTrigger(period=0.5, start_n=2, lost_timeout=1.0, max_photos=40)
    log, t = [], 0.0
    for k in range(150):                                         # 15 s @ 10 Hz
        seen = set()
        if 20 <= k < 60: seen.add("blue")                        # biru terlihat 2.0-6.0 s
        if 40 <= k < 80: seen.add("green")                       # hijau terlihat 4.0-8.0 s (tumpang tindih)
        if 110 <= k < 125: seen.add("blue")                      # biru muncul lagi 11-12.5 s -> sesi baru
        log += [(round(t, 1), e) for e in tr.update(t, seen)]
        t += 0.1
    shots = lambda c, s: [e for _, e in log if e["type"] == "shoot" and e["color"] == c and e["session"] == s]
    starts = [(e["color"], e["session"]) for _, e in log if e["type"] == "start"]
    stops = [(e["color"], e["session"]) for _, e in log if e["type"] == "stop"]
    print("start:", starts, "stop:", stops, "foto biru s1/s2, hijau s1:", len(shots("blue", 1)), len(shots("blue", 2)), len(shots("green", 1)))
    assert starts == [("blue", 1), ("green", 1), ("blue", 2)] and sorted(stops) == [("blue", 1), ("blue", 2), ("green", 1)]
    assert 7 <= len(shots("blue", 1)) <= 9 and 7 <= len(shots("green", 1)) <= 9 and 2 <= len(shots("blue", 2)) <= 4
    first_blue = next(t for t, e in log if e["type"] == "shoot" and e["color"] == "blue")
    assert first_blue <= 2.2                                     # foto pertama langsung saat terdeteksi (2 frame)
    # kedip 1 frame tidak memulai sesi, dan batas max_photos dipatuhi
    tr2 = pc.PhotoTrigger(0.1, 2, 1.0, 5); n = 0
    assert not tr2.update(0, {"blue"}) and not tr2.update(0.1, set())
    for k in range(100): n += sum(e["type"] == "shoot" for e in tr2.update(1 + k * 0.1, {"blue"}))
    assert n == 5
    print("PhotoTrigger: foto beruntun selama terlihat, sesi baru saat muncul lagi, kedip diabaikan, batas foto OK")


def test_pipeline_files():
    d = tempfile.mkdtemp()
    tr, t, n = pc.PhotoTrigger(0.5, 2, 1.0, 40), 0.0, 0
    for k in range(60):                                          # robot 'mendekat': kotak biru + hijau bergeser
        img = scene(blue=300 + k * 3 if k < 60 else None, green=30 + k)
        found = find(img)
        for ev in tr.update(t, set(found)):
            if ev["type"] == "shoot":
                det, rng = found[ev["color"]]
                pf, pcr, crop = pc.save_photo(d, img, det, rng, ev, t); n += 1
                assert os.path.exists(pf) and os.path.exists(pcr) and crop.size > 0
        t += 0.1
    b, g = glob.glob(d + "/blue/*_crop.jpg"), glob.glob(d + "/green/*_crop.jpg")
    print("file tersimpan: biru %d, hijau %d (di %s)" % (len(b), len(g), d))
    assert len(b) >= 3 and len(g) >= 5 and len(glob.glob(d + "/*/*_full.jpg")) == len(b) + len(g)
    cv2.imwrite("/tmp/photo_demo_crop.png", cv2.imread(sorted(b)[0]))


def test_two_cameras():
    """Kamera 1 (hidung) untuk detektor/planner, kamera 2 (atap) khusus foto kotak: URDF, bridge, config harus konsisten."""
    import re, xml.etree.ElementTree as ET
    root = os.path.join(os.path.dirname(__file__), "..")
    urdf = ET.parse(os.path.join(root, "urdf", "sedan_bot.urdf")).getroot()
    links = {l.get("name") for l in urdf.findall("link")}
    assert {"camera_link", "box_camera_link"} <= links
    joints = {j.get("name"): j.find("child").get("link") for j in urdf.findall("joint")}
    assert joints["box_camera_joint"] == "box_camera_link"
    topics = {g.get("reference"): g.find("sensor/topic").text for g in urdf.findall("gazebo") if g.find("sensor/topic") is not None}
    assert topics["camera_link"] == "camera/image_raw" and topics["box_camera_link"] == "box_camera/image_raw"
    launch = open(os.path.join(root, "launch", "sim.launch.py")).read()
    for t in ("/camera/image_raw", "/camera/camera_info", "/box_camera/image_raw", "/box_camera/camera_info"):
        assert t + "@sensor_msgs" in launch, t
    cfg = open(os.path.join(root, "config", "detect.yaml")).read()
    det, ph = cfg.split("box_photographer:")
    assert "image_topic: /camera/image_raw" in det and "image_topic: /box_camera/image_raw" in ph
    assert "info_topic: /box_camera/camera_info" in ph
    rviz = open(os.path.join(root, "rviz", "castle.rviz")).read()
    for t in ("/detect/box_camera_view", "/detect/box_photo_blue", "/detect/box_photo_green"):
        assert t in rviz, t
    print("2 kamera: URDF + bridge + config + RViz konsisten (detektor pakai /camera, foto kotak pakai /box_camera)")


def test_high_res_camera2():
    """Kamera 2 beresolusi 800x600 dengan FOV sama: deteksi + jarak kotak tetap masuk akal."""
    K2 = dc.intrinsics(800, 600, 1.8)
    img = np.zeros((600, 800, 3), np.uint8); img[:] = (230, 217, 204); img[290:] = (51, 84, 122)
    cv2.rectangle(img, (300, 300), (400, 420), (230, 80, 25), -1)          # kotak biru, tinggi 120 px
    f = pc.find_boxes(img, dc.DEFAULT_HSV, K2, 0.5, 150, 0.6, 4.0)
    assert set(f) == {"blue"}
    rng = f["blue"][1]; assert abs(rng - K2[1] * 0.5 / 120) < 0.1, rng
    print("kamera 2 (800x600): kotak biru terdeteksi, jarak %.2f m" % rng)


if __name__ == "__main__":
    for f in (test_find, test_trigger_realtime, test_pipeline_files, test_two_cameras, test_high_res_camera2):
        f(); print("OK", f.__name__)
