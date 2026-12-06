"""Tes tanpa ROS: warna Gazebo -> deteksi, proyeksi ukuran -> posisi, dan simulasi tertutup (kamera virtual + A* + pursuit)
di arena sebenarnya dari course.py. Jalankan:  python3 test/test_all.py"""
import math, os, sys, random
import cv2, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from nurulnadia_uts import course, detect_core as dc, planner_core as pc

K = dc.intrinsics(640, 480, 1.8)
CAM = (0.8, 0.0, 0.26)      # kamera di base_footprint: x 0.8, z 0.1+0.06 = 0.16 ... (dipakai di bawah: 0.16)
CAM_H, CAM_PITCH = 0.16, 0.1


def cam_pose(x, y, yaw):
    """R,t kamera_link di frame dunia untuk robot di (x,y,yaw) (base_footprint)."""
    cy, sy = math.cos(yaw), math.sin(yaw)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    cp, sp = math.cos(CAM_PITCH), math.sin(CAM_PITCH)
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    return Rz @ Ry, np.array([x + 0.8 * cy, y + 0.8 * sy, CAM_H])


# ---------------------------------------------------------------- 1. warna
def shade(rgb, k):
    return tuple(int(255 * min(1, c * k)) for c in rgb[::-1])   # -> BGR


def synth(light):
    img = np.zeros((480, 640, 3), np.uint8)
    img[:] = shade((0.8, 0.85, 0.9), light)                       # langit
    img[230:] = shade((0.48, 0.33, 0.20), light)                  # lantai tanah coklat (HARUS diabaikan)
    img[300:] = shade((0.48, 0.33, 0.20), light * 0.9)
    cv2.rectangle(img, (0, 395), (639, 479), shade((0.58, 0.59, 0.62), light), -1)   # jalan beton

    def sphere(cx, cy, r, rgb):
        for i in range(r, 0, -1):         # gradien radial seperti render 3D
            k = light * (0.6 + 0.4 * (1 - i / r))
            cv2.circle(img, (cx + (r - i) // 4, cy - (r - i) // 4), i, shade(rgb, k), -1)
    sphere(110, 290, 30, (0.1, 0.85, 0.1))     # bola hijau
    sphere(250, 300, 40, (0.9, 0.1, 0.1))      # bola merah
    sphere(400, 280, 20, (0.1, 0.3, 0.9))      # bola biru
    cv2.rectangle(img, (490, 240), (590, 340), shade((0.1, 0.3, 0.9), light), -1)   # kotak biru
    cv2.rectangle(img, (30, 200), (100, 280), shade((0.2, 0.7, 0.3), light), -1)    # kotak hijau 'bgreen'
    cv2.rectangle(img, (30, 200), (45, 280), shade((0.2, 0.7, 0.3), light * 0.7), -1)  # sisi lebih gelap
    return img


def test_colors():
    exp = sorted([("ball", "green"), ("ball", "red"), ("ball", "blue"), ("box", "blue"), ("box", "green")])
    for light in (1.0, 0.85, 0.7, 0.55):
        d = dc.detect(synth(light), min_area=150)
        got = sorted((x.label, x.color) for x in d)
        print("cahaya %.2f ->" % light, got)
        assert got == exp, (light, got)
    cv2.imwrite("/tmp/det_v3.png", dc.annotate(synth(0.85), dc.detect(synth(0.85))))


def test_green_robust():
    """Bola hijau harus tetap terdeteksi walau warna render bergeser (lebih pucat/gelap) dan ukurannya kecil (jauh)."""
    def scene(ball_rgb, r, light, box_rgb=(0.2, 0.7, 0.3)):
        img = np.zeros((480, 640, 3), np.uint8)
        img[:] = shade((0.8, 0.85, 0.9), light)
        img[230:] = shade((0.48, 0.33, 0.20), light)                       # lantai tanah coklat
        cv2.rectangle(img, (0, 395), (639, 479), shade((0.58, 0.59, 0.62), light), -1)   # jalan beton
        for i in range(r, 0, -1):
            k = light * (0.6 + 0.4 * (1 - i / r))
            cv2.circle(img, (160 + (r - i) // 4, 300 - (r - i) // 4), i, shade(ball_rgb, k), -1)
        cv2.rectangle(img, (400, 260), (480, 320), shade(box_rgb, light), -1)
        return img
    for ball_rgb in [(0.1, 0.85, 0.1), (0.25, 0.8, 0.25), (0.3, 0.7, 0.3), (0.05, 0.6, 0.05)]:
        for r in (30, 14):
            for light in (1.0, 0.7, 0.5):
                d = dc.detect(scene(ball_rgb, r, light), min_area=100)
                got = sorted((x.label, x.color) for x in d)
                assert got == [("ball", "green"), ("box", "green")], (ball_rgb, r, light, got)
    print("hijau: bola & kotak terbaca di semua variasi warna/ukuran/cahaya")


# ---------------------------------------------------------------- 2. proyeksi ukuran
def test_projection():
    yaw = 0.4
    R, t = cam_pose(3.0, 2.0, yaw)
    for (ox, oy, H, zc) in [(3.0 + 2.5 * math.cos(yaw + .2), 2.0 + 2.5 * math.sin(yaw + .2), 0.5, 0.25),
                            (3.0 + 1.2 * math.cos(yaw - .3), 2.0 + 1.2 * math.sin(yaw - .3), 0.5, 0.25)]:
        P = np.array([ox, oy, zc]) - t
        pc_ = R.T @ P
        a, b = -pc_[1] / pc_[0], -pc_[2] / pc_[0]
        u, v = K[2] + K[0] * a, K[3] + K[1] * b
        h_px = K[1] * H / pc_[0]
        pw, r = dc.project_by_size(u, v, h_px, H, K, R, t)
        print("proyeksi: benar (%.2f,%.2f) -> hasil (%.2f,%.2f)" % (ox, oy, pw[0], pw[1]))
        assert math.hypot(pw[0] - ox, pw[1] - oy) < 0.02


# ---------------------------------------------------------------- 3. simulasi tertutup
def body_hits(x, y, yaw, circles, rects):
    """Jarak bebas terkecil badan mobil (persegi panjang) ke bola/kotak. Negatif = menabrak."""
    c, s = math.cos(yaw), math.sin(yaw)
    best = 1e9
    for (bx, by, r) in circles:
        dx, dy = bx - x, by - y
        lx, ly = c * dx + s * dy, -s * dx + c * dy
        qx, qy = min(max(lx, -0.25), 0.80), min(max(ly, -0.30), 0.30)
        best = min(best, math.hypot(lx - qx, ly - qy) - r)
    for (x1, y1, x2, y2) in rects:     # kotak/dinding: pakai 4 titik sudut badan + tengah sisi
        for lx, ly in [(-.25, -.3), (-.25, .3), (.8, -.3), (.8, .3), (.275, -.3), (.275, .3), (.8, 0), (-.25, 0)]:
            px, py = x + c * lx - s * ly, y + s * lx + c * ly
            dx = max(x1 - px, 0, px - x2); dy = max(y1 - py, 0, py - y2)
            d = math.hypot(dx, dy) if (dx or dy) else -min(px - x1, x2 - px, py - y1, y2 - py)
            best = min(best, d)
    return best


def run_side(side, seed=1, noise=0.03, prior=False):
    random.seed(seed)
    grid = pc.Grid(*course.bounds(), 0.25)
    goals = pc.densify(course.route_world(side), 2.0, course.catmull_rom)
    hx, hy = course.BOX_SIZE[0] / 2, course.BOX_SIZE[1] / 2
    truth_c = [(x, y, course.BALL_R) for x, y, _ in course.balls(side)] + [(x, y, course.BLUE_BALL_R) for x, y in course.blue_balls(side)]
    truth_r = []
    for uv in (course.BLUE_BOX, course.GREEN_BOX):
        x, y = course.world_xy(*uv, side)
        truth_r.append((x - hx, y - hy, x + hx, y + hy))
    walls = [(x - su / 2, y - sv / 2, x + su / 2, y + sv / 2) for x, y, su, sv in course.hut_walls(side)]
    mem = dc.ObjectMemory(0.5, 3)
    x, y = course.world_xy(*course.START, side); yaw = course.START_YAW
    gi, path, t, dt = 1, [], 0.0, 0.05
    min_clear, hits, nxt_plan, nxt_obs = 1e9, 0, 0.0, 0.0
    done = False
    while t < 500 and not done:
        if t >= nxt_obs:                      # kamera virtual 7.5 Hz
            nxt_obs += 1 / 7.5
            R, tc = cam_pose(x, y, yaw)
            items = [("ball", "x", bx, by, 0.5) for bx, by, _ in truth_c] + \
                    [("box", "x", (a + c_) / 2, (b + d_) / 2, 0.5) for a, b, c_, d_ in truth_r]
            for lab, col, ox, oy, H in items:
                P = np.array([ox, oy, H / 2]) - tc
                pcm = R.T @ P
                if pcm[0] < 0.1:
                    continue
                bear = math.atan2(pcm[1], pcm[0])
                r = math.hypot(pcm[0], pcm[1])
                if abs(bear) > math.radians(34) or r > 4.5 or r < 0.7:
                    continue
                rn = r * (1 + random.gauss(0, noise)); bn = bear + random.gauss(0, math.radians(0.4))
                ph = np.array([tc[0], tc[1]]) + rn * np.array([math.cos(yaw + bn), math.sin(yaw + bn)])
                if lab == "box":
                    ph += 0.3 * np.array([math.cos(yaw + bn), math.sin(yaw + bn)])
                mem.update(lab, col, float(ph[0]), float(ph[1]))
        if t >= nxt_plan:
            nxt_plan += 1.0
            circ = list(truth_c) if prior else [(o["x"], o["y"], course.BALL_R) for o in mem.confirmed() if o["label"] == "ball"]
            rect = list(walls) + (list(truth_r) if prior else [(o["x"] - hx - .05, o["y"] - hy - .05, o["x"] + hx + .05, o["y"] + hy + .05)
                                                              for o in mem.confirmed() if o["label"] == "box"])
            raw = pc.build_raw(grid, circ, rect)
            while gi < len(goals) - 1 and math.dist(goals[gi], (x, y)) < 0.7:
                gi += 1
            full, cur = [], (x, y)
            for k in range(gi, min(len(goals), gi + 4)):
                seg, info = pc.plan(grid, raw, cur, goals[k], 0.5, 1.5, 8.0)
                if seg is None:
                    break
                full += seg if not full else seg[1:]
                cur = seg[-1]
            if full:
                path = full
        if not path:
            t += dt; continue
        dend = math.dist(goals[-1], (x, y))
        if gi >= len(goals) - 1 and dend < 0.3:
            done = True; break
        v, w = pc.pure_pursuit(path, (x, y, yaw), 0.5, 0.9, 1.5, slow_to=goals[-1] if gi >= len(goals) - 1 else None)
        x += v * math.cos(yaw) * dt; y += v * math.sin(yaw) * dt; yaw += w * dt
        cl = min(body_hits(x, y, yaw, truth_c, truth_r + walls), 9)
        min_clear = min(min_clear, cl)
        hits += cl < 0
        t += dt
    ghosts = 0
    for o in mem.confirmed():
        if o["label"] == "ball":
            if min(math.hypot(o["x"] - bx, o["y"] - by) for bx, by, _ in truth_c) > 0.5:
                ghosts += 1
    return done, t, min_clear, hits, len(mem.confirmed()), len(truth_c) + len(truth_r), ghosts


def test_closed_loop():
    for side in ("left",):   # satu lapangan
        done, t, mc, hits, nconf, ntruth, gh = run_side(side)
        print("%s: selesai=%s waktu=%.0fs jarak-bebas-min=%.2f m tabrakan=%d objek-terkonfirmasi=%d/%d hantu=%d" % (side, done, t, mc, hits, nconf, ntruth, gh))
        assert done and hits == 0 and mc > 0.15 and gh == 0


if __name__ == "__main__":
    for f in (test_colors, test_green_robust, test_projection, test_closed_loop):
        f(); print("OK", f.__name__)
