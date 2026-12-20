"""Digitize the lift curves of NACA TN 2445 (Purser and Spearman, 1951) for the blind test in REGISTRATION.md.

Run: python digitize.py <path to the NTRS PDF 19930083063.pdf>. Needs pdftoppm, numpy and opencv-python. Each page is
rendered at 300 dpi; all coordinates below are pixels on those renders. Every figure is calibrated from its own
gridlines (2 deg of angle of attack per row, 0.1 of C_L per column, checked against the axis labels), with the
alpha = 0 row and the C_L = 0 column located from the labels and snapped to the gridline lattice.

Two ways of locating the psi = 0 markers:
  blob   - single clean curves: the marker nearest each nominal angle is found automatically (gridlines removed,
           box-filtered, peak, centroid), and its own alpha and C_L are measured.
  manual - crowded charts (several models or yaw angles on one curve): marker centres picked by eye on zoomed
           renders, recorded below as page pixels, converted with the same calibration.
  symbol - figure 9: circle and square templates matched along each grid row.
The slope is the least-squares line through every psi = 0 point at nominal -4 to +6 deg (measured -4.5 to 6.5).
"""
import json
import subprocess
import sys
import tempfile
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent


def gridlines(inv, axis, frac=0.3):
    prof = inv.mean(axis=1 if axis == 0 else 0)
    thr = prof.mean() + (prof.max() - prof.mean()) * frac
    groups = []
    for i in np.where(prof > thr)[0]:
        if groups and i - groups[-1][-1] <= 3:
            groups[-1].append(i)
        else:
            groups.append([i])
    return np.array([float(np.average(g, weights=prof[g])) for g in groups])


def spacing(lines):
    d = np.diff(lines)
    m = np.median(d)
    return float(np.mean(d[abs(d - m) < 0.08 * m]))


def snap(lines, ref, d):
    r = ((lines - ref + d / 2) % d) - d / 2
    return ref + float(np.median(r[abs(r) < d / 4]))


def calibrate(img, box, a0, cl0):
    x0, y0, x1, y1 = box
    inv = 255 - img[y0:y1, x0:x1].astype(np.float32)
    hy, vx = gridlines(inv, 0) + y0, gridlines(inv, 1) + x0
    dy, dx = spacing(hy), spacing(vx)
    return snap(hy, a0, dy), snap(vx, cl0, dx), dy, dx, inv, hy, vx


def blob(img, job, cal):
    ya0, xc0, dy, dx, inv, hy, vx = cal
    x0, y0 = job["box"][:2]
    r = job["r"]
    m = (inv > 70).astype(np.float32)
    for y in hy - y0:
        m[max(0, int(round(y)) - 2):int(round(y)) + 3, :] = 0
    for x in vx - x0:
        m[:, max(0, int(round(x)) - 2):int(round(x)) + 3] = 0
    sm = cv2.blur(m, (2 * r + 1, 2 * r + 1))
    lo, hi = job["xlim"][0] - x0, job["xlim"][1] - x0
    pts = []
    for a in (-4, -2, 0, 2, 4, 6):
        yr = ya0 - y0 - a / 2 * dy
        ylo, yhi = int(yr - 0.45 * dy), int(yr + 0.45 * dy) + 1
        sub = sm[ylo:yhi, lo:hi]
        iy, ix = np.unravel_index(np.argmax(sub), sub.shape)
        py, px = iy + ylo, ix + lo
        w = m[py - r:py + r + 1, px - r:px + r + 1]
        yy, xx = np.mgrid[py - r:py + r + 1, px - r:px + r + 1]
        pts.append((float((w * xx).sum() / w.sum()) + x0, float((w * yy).sum() / w.sum()) + y0))
    return pts


def symbol(img, job, cal):
    ya0, xc0, dy, dx, inv, hy, vx = cal
    x0, y0 = job["box"][:2]
    r = job["r"]
    s = 2 * r + 9
    t = np.zeros((s, s), np.float32)
    if job["kind"] == "circle":
        cv2.circle(t, (s // 2, s // 2), r, 1.0, 2, cv2.LINE_AA)
    else:
        cv2.rectangle(t, (s // 2 - r, s // 2 - r), (s // 2 + r, s // 2 + r), 1.0, 2)
    res = cv2.matchTemplate(inv, t - t.mean(), cv2.TM_CCOEFF_NORMED)
    pts = []
    for a in job["alphas"]:
        yr = ya0 - y0 - a / 2 * dy
        ylo = int(yr - s / 2 - 4)
        sub = res[ylo:int(yr - s / 2 + 4) + 1, :].copy()
        sub[:, :job["xlim"][0] - x0] = -1
        sub[:, job["xlim"][1] - x0:] = -1
        _, _, _, loc = cv2.minMaxLoc(sub)
        pts.append((loc[0] + s / 2 - 0.5 + x0, loc[1] + ylo + s / 2 - 0.5 + y0))
    return pts


def manual(job):
    sx, sy, s = job["view"]
    return [(sx + x / s, sy + y / s) for x, y in job["picks"]]


def J(model, fig, page, how, box, a0, cl0, **kw):
    return dict(model=model, figure=fig, page=page, how=how, box=box, a0=a0, cl0=cl0, **kw)


# page pixel coordinates at 300 dpi; 'view' = (x origin, y origin, zoom) of the render the manual picks were read from
JOBS = [
    J(1, 6, 37, "blob", (650, 1280, 1430, 1800), 1586, 878, r=7, xlim=(725, 1350)),
    J(2, 8, 39, "blob", (500, 900, 1750, 2050), 1753, 795, r=8, xlim=(690, 1360),
      note="plain-wing circles; the spoiler configurations overlie them at these angles"),
    J(3, 9, 40, "symbol", (650, 1950, 1700, 2650), 2459, 840, kind="circle", r=12, xlim=(690, 1520),
      alphas=(-2, 0, 2, 4, 6)),
    J(4, 9, 40, "symbol", (650, 1950, 1700, 2650), 2459, 840, kind="square", r=10, xlim=(690, 1520),
      alphas=(0, 2, 4, 6)),
    J(7, 12, 43, "blob", (300, 1100, 1650, 2250), 1600, 804, r=7, xlim=(630, 1360)),
    J(8, 13, 44, "blob", (300, 1100, 1650, 2250), 1596, 727, r=8, xlim=(550, 1300)),
    J(9, 14, 45, "manual", (450, 1050, 1400, 1950), 1647, 743, view=(600, 1300, 1.3),
      picks=[(85, 579), (140, 516), (200, 450), (258, 386), (317, 323), (374, 262)],
      note="plain-airfoil circles, beside the leading-edge flap and slat points"),
    J(10, 15, 46, "manual", (500, 1600, 1700, 2600), 2429, 689, view=(600, 1900, 0.9),
      picks=[(97, 476), (167, 409), (245, 344), (329, 276)], note="circles, A = 5.2"),
    J(11, 15, 46, "manual", (500, 1600, 1700, 2600), 2429, 689, view=(600, 1900, 0.9),
      picks=[(88, 476), (157, 409), (235, 343), (315, 277)], note="squares, A = 4.5"),
    J(12, 16, 47, "blob", (450, 1150, 1450, 2000), 1633, 808, r=7, xlim=(570, 1400)),
    J(13, 17, 48, "blob", (450, 1700, 1650, 2700), 2317, 898, r=11, xlim=(590, 1550)),
    J(14, 18, 49, "blob", (550, 1900, 1750, 2700), 2252, 1146, r=10, xlim=(690, 1700)),
    J(15, 19, 50, "manual", (600, 1700, 1800, 2650), 2495, 825, view=(780, 2150, 1.5),
      picks=[(55, 507), (197, 406), (332, 301), (458, 195)], note="circles, A = 6"),
    J(16, 19, 50, "manual", (600, 1700, 1800, 2650), 2495, 825, view=(780, 2150, 1.5),
      picks=[(38, 507), (148, 407), (246, 302), (334, 200)], note="squares, A = 3"),
    J(17, 21, 53, "manual", (550, 1250, 1450, 1900), 1622, 930, view=(720, 1460, 2.4),
      picks=[(200, 608), (320, 497), (428, 390), (540, 280), (645, 170), (760, 60)],
      note="psi = 0 circles in the yaw sweep; at positive angles they sit inside a cluster of other yaw angles"),
    J(18, 22, 55, "manual", (550, 1250, 1450, 1900), 1604, 882, view=(650, 1400, 1.6),
      picks=[(166, 482), (257, 405), (350, 327), (445, 252), (540, 176), (628, 97)], note="psi = 0 circles"),
    J(19, 23, 57, "manual", (650, 1300, 1550, 1950), 1667, 992, view=(760, 1450, 1.6),
      picks=[(205, 500), (280, 424), (360, 348), (438, 272), (514, 198), (596, 123)], note="psi = 0 circles"),
    J(20, 24, 59, "manual", None, 1507.9, 1127, view=(950, 1300, 1.9), dy=50.0, dx=49.7,
      picks=[(190, 588), (258, 492), (314, 396), (373, 300), (432, 205), (500, 110)],
      note="psi = 0 circles; gridlines too broken for automatic spacing, so dy and dx were measured by hand"),
    J(21, 25, 60, "manual", (560, 1900, 1500, 2700), 2600, 648, view=(600, 2200, 1.4),
      picks=[(66, 572), (180, 472), (289, 376), (399, 280)], note="circles, A = 5.2"),
    J(22, 25, 60, "manual", (560, 1900, 1500, 2700), 2600, 648, view=(600, 2200, 1.4),
      picks=[(70, 573), (180, 472), (282, 376), (371, 283)], note="squares, A = 4.5"),
    J(23, 26, 61, "blob", (600, 1300, 1400, 2000), 1686, 906, r=8, xlim=(730, 1300)),
    J(24, 27, 62, "blob", (450, 1150, 1300, 1900), 1607, 856, r=8, xlim=(680, 1270)),
    J(25, 28, 63, "blob", (250, 1150, 1100, 1900), 1692, 762, r=8, xlim=(630, 1100)),
    J(26, 29, 64, "blob", (600, 1250, 1300, 1950), 1590, 891, r=8, xlim=(720, 1200)),
    J(27, 31, 66, "manual", (550, 1950, 1650, 2750), 2381, 948, view=(450, 2150, 0.95),
      picks=[(404, 313), (447, 247), (489, 181), (541, 116), (596, 45)],
      note="tested at odd angles (-3, -1, 1, 3, 5.5 deg), between the grid rows"),
    J(28, 32, 67, "manual", (550, 1200, 1300, 1950), 1629, 822, view=(560, 1350, 1.2),
      picks=[(236, 457), (279, 397), (318, 338), (373, 272), (416, 210), (467, 150)], note="psi = 0 circles"),
    J(29, 34, 69, "manual", (650, 1700, 1650, 2700), 2635, 747, view=(62, 2150, 1.0),
      picks=[(701, 488), (747, 416), (797, 346), (849, 273)], note="circles, A = 3"),
    J(30, 34, 69, "manual", (650, 1700, 1650, 2700), 2635, 747, view=(62, 2150, 1.0),
      picks=[(690, 488), (722, 416), (764, 349), (803, 282)], note="squares, A = 1.5"),
]


def main(pdf):
    out = {}
    with tempfile.TemporaryDirectory() as tmp:
        for job in JOBS:
            png = Path(tmp) / f"p-{job['page']}.png"
            if not png.exists():
                subprocess.run(["pdftoppm", "-r", "300", "-f", str(job["page"]), "-l", str(job["page"]), "-png",
                                "-singlefile", pdf, str(png.with_suffix(""))], check=True)
            img = cv2.imread(str(png), 0)
            if job["box"] is None:
                ya0, xc0, dy, dx, cal = job["a0"], job["cl0"], job["dy"], job["dx"], None
            else:
                cal = calibrate(img, job["box"], job["a0"], job["cl0"])
                ya0, xc0, dy, dx = cal[:4]
            pts = {"blob": lambda: blob(img, job, cal), "symbol": lambda: symbol(img, job, cal),
                   "manual": lambda: manual(job)}[job["how"]]()
            ac = [((ya0 - y) / dy * 2, (x - xc0) / dx * 0.1) for x, y in pts]
            used = [(a, c) for a, c in ac if -4.5 <= a <= 6.5]
            slope = float(np.polyfit([a for a, _ in used], [c for _, c in used], 1)[0])
            out[str(job["model"])] = {
                "figure": job["figure"], "method": job["how"], "note": job.get("note", ""),
                "points_alpha_deg_CL": [[round(a, 2), round(c, 4)] for a, c in used],
                "lift_slope_per_deg": round(slope, 5),
                "calibration_px": {"alpha0_row": round(ya0, 1), "CL0_col": round(xc0, 1),
                                   "px_per_2deg": round(dy, 2), "px_per_0.1CL": round(dx, 2)}}
            print(job["model"], round(slope, 5), len(used), flush=True)
    (HERE / "measured.json").write_text(json.dumps(out, indent=1) + "\n")


if __name__ == "__main__":
    main(sys.argv[1])
