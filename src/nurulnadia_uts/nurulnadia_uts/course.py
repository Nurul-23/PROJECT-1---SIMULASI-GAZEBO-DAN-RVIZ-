"""Data arena + rute (satuan meter) - SATU lapangan segi-delapan 36 x 24 m (sudut dipotong), dinding polos; rute mengikuti peta soal.

Koordinat lokal (u, v): u 0..ARENA_W (kiri->kanan), v 0..ARENA_H (bawah->atas).
Koordinat dunia: x = u - ARENA_W/2 , y = v - ARENA_H/2  (pusat lapangan = (0,0)).
Rute berputar BERLAWANAN arah jarum jam (start gubuk kanan-bawah, naik lewat sisi kanan); hijau di luar loop, merah di dalam loop.
"""
import math

# ---------------------------------------------------------------- bentuk lapangan
ARENA_W, ARENA_H = 36.0, 24.0        # ukuran persegi panjang dasar (m)
CHAMFER = 4.0                        # sudut dipotong miring sepanjang ini (m) -> segi-delapan
BALL_R = 0.25
WALL_H, WALL_T = 1.2, 0.3

HX, HY = ARENA_W / 2, ARENA_H / 2
_D = CHAMFER * math.sqrt(2)


def bounds(margin=0.15):
    """(x_min, x_max, y_min, y_max) dunia, untuk grid planner."""
    return (-HX - margin, HX + margin, -HY - margin, HY + margin)


# ---------------------------------------------------------------- warna jalan
ROAD_COLOR = 'clay'                  # lintasan: coklat pasir/tanah liat (bukan abu/hitam); lihat COLORS di gen_world.py / COL di arena_markers.py
LANE_COLOR = 'yellow'                # marka putus-putus di tengah jalan
FLOOR_COLOR = 'white'                # lantai lapangan: putih
OUTSIDE_COLOR = 'slate_ground'       # tanah di luar dinding
WALL_COLOR = 'cream'                 # dinding polos
ROOF_COLOR = 'slate'                 # atap gubuk
GRID_COLOR = 'black'                 # garis grid di lantai
GRID_STEP = 2.0                      # jarak antar garis grid (m)
GRID_W = 0.04                        # tebal garis grid (m)

# ---------------------------------------------------------------- bola + rute
# Rute BERLAWANAN arah jarum jam. Tiap pasangan bola: hijau di LUAR loop, merah di DALAM loop,
# berjarak 2.0 m (masing-masing 1.0 m dari tengah rute). Jumlah (sesuai peta): kiri 3, atas 4, kanan 3 pasang.
def _pair(cu, cv, side):
    d = 1.0
    if side == 'right':   # naik di sisi kanan: luar = timur
        return ((cu + d, cv), (cu - d, cv))
    if side == 'left':    # turun di sisi kiri: luar = barat
        return ((cu - d, cv), (cu + d, cv))
    return ((cu, cv + d), (cu, cv - d))   # sisi atas (ke kiri): luar = utara


# Tata letak mengikuti peta (acuan 30 x 30), lalu diskalakan ke lapangan 36 x 24: u x1.2, v x0.914.
def _m(u, v):
    return (round(u * 1.2, 2), round(2.2 + (v - 2.2) * 0.914, 2))


RIGHT_C = [(30.2, 8.2), (29.4, 11.0), (30.4, 13.8)]                                # sisi kanan (naik, berkelok; amplitudo liuk dijaga landai)
TOP_C = [_m(18.3, 23.1), _m(16.4, 23.1), _m(14.5, 23.1), _m(12.6, 23.1)]           # sisi atas (ke kiri)
LEFT_C = [_m(4.7, 18.2), _m(3.1, 15.0), _m(2.9, 12.0)]                             # sisi kiri (turun)
PAIRS = ([_pair(u, v, 'right') for u, v in RIGHT_C] + [_pair(u, v, 'top') for u, v in TOP_C]
         + [_pair(u, v, 'left') for u, v in LEFT_C])

# titik tengah rute (dilalui robot), P0 = posisi start (di depan gubuk kanan-bawah)
HUT_U, HUT_V = 30.6, 2.3
ROUTE = [
    (HUT_U, 2.2), _m(25.5, 5.0), (30.5, 6.6), RIGHT_C[0], (29.8, 9.6), RIGHT_C[1], (29.9, 12.4), RIGHT_C[2],
    _m(26.0, 18.5), _m(25.0, 20.6), _m(22.6, 22.0),
    *TOP_C, _m(9.3, 22.8), _m(6.6, 21.3), _m(5.4, 19.7),
    *LEFT_C, _m(3.0, 8.7), _m(3.8, 6.0), _m(6.2, 4.3), _m(9.5, 3.5), _m(13.0, 2.9), _m(16.8, 2.5), _m(19.8, 2.3),
    (HUT_U - 3.3, HUT_V),          # berhenti di depan 3 bola biru (sisi kiri gubuk)
]
START = ROUTE[0]
START_YAW = math.pi / 2          # menghadap +y (atas)
BLUE_BALL_R = BALL_R
BOX_SIZE = (0.8, 0.5, 0.5)       # kotak objek biru/hijau
BOX_ALONG = 1.1                  # geser sepanjang rute: biru agak mundur, hijau agak maju
BOX_OFFSET = 1.0                 # jarak tiap kotak dari garis rute (rute lewat di sela-selanya)
BOX_ANCHOR = _m(6.2, 4.3)        # kotak biru/hijau ditaruh di sekitar titik ini (pojok kiri-bawah)
BLUE_BALLS = [(HUT_U - 1.05, HUT_V - 0.65), (HUT_U - 1.05, HUT_V + 0.1), (HUT_U - 1.05, HUT_V + 0.85)]  # menempel di dinding kiri gubuk
PAD = (HUT_U, HUT_V, 1.5, 2.0)   # lantai papan di dalam gubuk (u, v, lebar, panjang)
# Gubuk start (terbuka di sisi depan/atas): dinding (u, v, lebar_u, panjang_v), tinggi 1.0 m
HUT_H = 1.0
HUT_WALLS = [(HUT_U - 0.75, HUT_V, 0.1, 2.0), (HUT_U + 0.75, HUT_V, 0.1, 2.0), (HUT_U, HUT_V - 0.95, 1.6, 0.1)]
HUT_ROOF = (HUT_U, HUT_V, 2.4)   # pusat u, v dan panjang atap (sepanjang v)
HUT_POSTS = [(HUT_U - 0.75, HUT_V + 1.0), (HUT_U + 0.75, HUT_V + 1.0)]

# (cx, cy, sx, sy, yaw) dunia. sx = panjang searah yaw.
_S = 0.15
WALLS = [
    (0, HY, ARENA_W - 2 * CHAMFER + 2 * _S, WALL_T, 0.0),          # atas
    (0, -HY, ARENA_W - 2 * CHAMFER + 2 * _S, WALL_T, 0.0),         # bawah
    (-HX, 0, WALL_T, ARENA_H - 2 * CHAMFER + 2 * _S, 0.0),         # kiri
    (HX, 0, WALL_T, ARENA_H - 2 * CHAMFER + 2 * _S, 0.0),          # kanan
]
if CHAMFER > 0:
  WALLS += [
    # sudut miring (chamfer)
    (HX - CHAMFER / 2, HY - CHAMFER / 2, _D + WALL_T, WALL_T, -math.pi / 4),     # kanan-atas
    (-HX + CHAMFER / 2, HY - CHAMFER / 2, _D + WALL_T, WALL_T, math.pi / 4),     # kiri-atas
    (HX - CHAMFER / 2, -HY + CHAMFER / 2, _D + WALL_T, WALL_T, math.pi / 4),     # kanan-bawah
    (-HX + CHAMFER / 2, -HY + CHAMFER / 2, _D + WALL_T, WALL_T, -math.pi / 4),   # kiri-bawah
  ]


def world_xy(u, v, side=None):
    """`side` dipertahankan supaya kode lama tetap jalan, tapi sekarang cuma ada satu lapangan."""
    return u - HX, v - HY


def route_world(side=None):
    return [world_xy(u, v) for u, v in ROUTE]


def balls(side=None):
    out = []
    for g, r in PAIRS:
        out.append((*world_xy(*g), "green"))
        out.append((*world_xy(*r), "red"))
    return out


def hut_walls(side=None):
    return [(*world_xy(u, v), su, sv) for u, v, su, sv in HUT_WALLS]


ROAD_W = 4.0                     # lebar jalan (m): cukup lebar untuk bola kiri-kanan, kotak biru/hijau, dan badan robot
ROAD_EXTRA = [(HUT_U - 3.3, HUT_V), (HUT_U - 1.4, HUT_V)]   # jalan lanjutan menuju gubuk start


def road_points(side=None):
    """Titik tengah jalan (dunia) = rute halus + lanjutan ke gubuk."""
    pts = catmull_rom(route_world(), step=0.3)
    ext = [world_xy(u, v) for u, v in ROAD_EXTRA]
    for a, b in zip(ext[:-1], ext[1:]):
        n = max(1, int(math.dist(a, b) / 0.3))
        pts += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(1, n + 1)]
    return pts


def grid_lines(step=None):
    """Segmen garis grid lantai (x0, y0, x1, y1) dunia, dipotong mengikuti bentuk segi-delapan lapangan."""
    step = step or GRID_STEP
    lim = HX + HY - CHAMFER          # batas |x|+|y| akibat sudut dipotong
    out = []
    n = int(HX // step)
    for i in range(-n, n + 1):
        x = i * step
        h = min(HY, lim - abs(x))
        if h > 0:
            out.append((x, -h, x, h))
    n = int(HY // step)
    for j in range(-n, n + 1):
        y = j * step
        h = min(HX, lim - abs(y))
        if h > 0:
            out.append((-h, y, h, y))
    return out


def blue_balls(side=None):
    return [world_xy(u, v) for u, v in BLUE_BALLS]


def catmull_rom(points, step=0.2, alpha=0.5):
    """Spline centripetal Catmull-Rom -> rute halus."""
    pts = [points[0]] + list(points) + [points[-1]]
    out = []
    for i in range(1, len(pts) - 2):
        p0, p1, p2, p3 = pts[i - 1], pts[i], pts[i + 1], pts[i + 2]
        t0 = 0.0
        t1 = t0 + max(math.dist(p0, p1), 1e-6) ** alpha
        t2 = t1 + max(math.dist(p1, p2), 1e-6) ** alpha
        t3 = t2 + max(math.dist(p2, p3), 1e-6) ** alpha
        n = max(2, int(math.dist(p1, p2) / step))
        for k in range(n):
            t = t1 + (t2 - t1) * k / n

            def lerp(a, b, ta, tb):
                return tuple(((tb - t) * a[j] + (t - ta) * b[j]) / (tb - ta) for j in range(2))
            a1, a2, a3 = lerp(p0, p1, t0, t1), lerp(p1, p2, t1, t2), lerp(p2, p3, t2, t3)
            b1, b2 = lerp(a1, a2, t0, t2), lerp(a2, a3, t1, t3)
            out.append(lerp(b1, b2, t1, t2))
    out.append(tuple(points[-1]))
    return out


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def pursuit_cmd(route, idx, x, y, yaw, speed=0.5, look=0.9, w_max=1.5):
    """Pure pursuit. return (v, w, idx_baru, selesai)."""
    hi = min(idx + 40, len(route) - 1)
    idx = min(range(idx, hi + 1), key=lambda i: (route[i][0] - x) ** 2 + (route[i][1] - y) ** 2)
    if idx > len(route) // 2 and math.dist(route[-1], (x, y)) < 0.3:
        return 0.0, 0.0, idx, True
    tgt = route[-1]
    for i in range(idx, len(route)):
        if math.dist(route[i], (x, y)) >= look:
            tgt = route[i]
            break
    d = max(math.dist(tgt, (x, y)), 0.3)
    alpha = wrap(math.atan2(tgt[1] - y, tgt[0] - x) - yaw)
    v = speed * max(0.35, 1.0 - abs(alpha) / 1.0)
    if idx > len(route) // 2:     # melambat saat mendekati titik akhir
        v = min(v, max(0.15, 0.6 * math.dist(route[-1], (x, y))))
    w = max(-w_max, min(w_max, 2.0 * v * math.sin(alpha) / d))
    return v, w, idx, False


def _boxes(anchor=BOX_ANCHOR):
    """Kotak biru (di dalam loop) dan hijau (di luar loop) di kiri/kanan rute -> rute lewat di sela-selanya."""
    r = catmull_rom(ROUTE)
    i = min(range(1, len(r) - 1), key=lambda k: math.dist(r[k], anchor))
    tx, ty = r[i + 1][0] - r[i - 1][0], r[i + 1][1] - r[i - 1][1]
    n = math.hypot(tx, ty)
    lx, ly = -ty / n, tx / n          # normal KIRI arah jalan = sisi dalam loop (rute berlawanan jarum jam)
    m = r[i]
    dx, dy = tx / n, ty / n
    return ((m[0] + BOX_OFFSET * lx - BOX_ALONG * dx, m[1] + BOX_OFFSET * ly - BOX_ALONG * dy),
            (m[0] - BOX_OFFSET * lx + BOX_ALONG * dx, m[1] - BOX_OFFSET * ly + BOX_ALONG * dy))


BLUE_BOX, GREEN_BOX = _boxes()
