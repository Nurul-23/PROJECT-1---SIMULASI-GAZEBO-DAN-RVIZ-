"""Inti fitur FOTO KOTAK (tanpa ROS, bisa dites di PC biasa).

Begitu kamera melihat kotak BIRU / HIJAU, sesi pemotretan dimulai dan kamera memotret terus selama kotak masih
terlihat (real time, satu foto tiap `period` detik). Kalau kotak hilang dari pandangan > `lost_timeout` detik,
sesi selesai; kalau kotak muncul lagi, sesi baru dimulai. Warna biru dan hijau punya sesi sendiri-sendiri.
Modul ini hanya MEMAKAI detect_core (tidak mengubahnya)."""
import os

import cv2

from . import detect_core as dc

BOX_COLORS = ("blue", "green")


def find_boxes(bgr, hsv_ranges, K, box_h, min_area=150, min_range=0.6, max_range=4.0, allow_border=False):
    """Kembalikan {warna: Det} berisi kotak biru/hijau TERBESAR (terdekat) yang layak difoto, plus jaraknya.
    Hasil: {warna: (det, jarak_m)}. Jarak diperkirakan dari tinggi bbox (sama seperti detector_node)."""
    out = {}
    for d in dc.detect(bgr, hsv_ranges, min_area):
        if d.label != "box" or d.color not in BOX_COLORS:
            continue
        if d.touches_border and not allow_border:
            continue
        h_px = float(d.y2 - d.y1)
        rng = K[1] * box_h / max(h_px, 1.0)         # kedalaman ~ jarak ke kotak
        if rng < min_range or rng > max_range:
            continue
        if d.color not in out or d.area > out[d.color][0].area:
            out[d.color] = (d, rng)
    return out


class PhotoTrigger:
    """Mesin status pemicu foto per warna. update(t, warna_terlihat) -> daftar event:
       {"type": "start"|"shoot"|"stop", "color", "session", "idx"}"""

    def __init__(self, period=0.5, start_n=2, lost_timeout=1.0, max_photos=40):
        self.period, self.start_n = period, start_n
        self.lost_timeout, self.max_photos = lost_timeout, max_photos
        self.st = {c: {"active": False, "seen": 0, "last_seen": -1e9, "last_shot": -1e9, "session": 0, "count": 0}
                   for c in BOX_COLORS}

    def update(self, t, seen):
        ev = []
        for c in BOX_COLORS:
            s = self.st[c]
            if c in seen:
                s["seen"] += 1
                s["last_seen"] = t
                if not s["active"] and s["seen"] >= self.start_n:      # terlihat berturut-turut -> mulai sesi
                    s["active"], s["session"], s["count"], s["last_shot"] = True, s["session"] + 1, 0, -1e9
                    ev.append({"type": "start", "color": c, "session": s["session"], "idx": 0})
                if s["active"] and t - s["last_shot"] >= self.period and s["count"] < self.max_photos:
                    s["count"] += 1
                    s["last_shot"] = t
                    ev.append({"type": "shoot", "color": c, "session": s["session"], "idx": s["count"]})
            else:
                s["seen"] = 0
                if s["active"] and t - s["last_seen"] > self.lost_timeout:
                    s["active"] = False
                    ev.append({"type": "stop", "color": c, "session": s["session"], "idx": s["count"]})
        return ev


def crop_box(bgr, det, margin=0.25):
    """Potong gambar di sekitar kotak (margin relatif terhadap ukuran bbox)."""
    H, W = bgr.shape[:2]
    mx, my = int((det.x2 - det.x1) * margin), int((det.y2 - det.y1) * margin)
    return bgr[max(det.y1 - my, 0):min(det.y2 + my, H), max(det.x1 - mx, 0):min(det.x2 + mx, W)].copy()


def save_photo(save_dir, bgr, det, rng, ev, t):
    """Simpan foto: *_full.jpg (seluruh frame + kotak) dan *_crop.jpg (kotaknya saja). Kembalikan (path_full, path_crop, crop)."""
    folder = os.path.join(save_dir, ev["color"])
    os.makedirs(folder, exist_ok=True)
    base = os.path.join(folder, "kotak_%s_s%02d_%03d_t%.1f" % (ev["color"], ev["session"], ev["idx"], t))
    crop = crop_box(bgr, det)
    full = dc.annotate(bgr, [det], {0: rng})
    p_full, p_crop = base + "_full.jpg", base + "_crop.jpg"
    cv2.imwrite(p_full, full)
    cv2.imwrite(p_crop, crop)
    return p_full, p_crop, crop
