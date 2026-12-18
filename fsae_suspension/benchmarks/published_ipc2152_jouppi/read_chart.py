"""Read Figure 4 of Jouppi, 'The Value of IPC-2152' (IPC APEX 2010, S22-03) from the PDF's vector paths.

This is the reading method fixed in REGISTRATION.md. The axes are calibrated from the gridlines (0 and 800 sq mil,
0 and 30 A), each curve is matched to the label at its right-hand end, and its current at each registered
cross-section is interpolated linearly along the path. Points where a curve is not drawn, or lies above 30 A, are
left out. The paper is not in the repository; get it from IPC or a library.

    python read_chart.py E7S22_03.pdf      # writes chart_points.csv
"""
import csv
import sys
from pathlib import Path

import numpy as np

X0_PT, X800_PT = 158.8, 472.6        # page positions of the 0 and 800 sq mil gridlines, pt
Y0_PT, Y30_PT = 575.8, 399.1         # page positions of the 0 and 30 A gridlines, pt
CURVE_PATHS = range(110, 121)        # Figure 4's curve paths on page 4 (the page draws them twice)
AREAS_MIL2 = range(100, 801, 100)


def to_chart(x_pt: float, y_pt: float) -> tuple[float, float]:
    """Page point (pt) to chart (sq mil, A)."""
    return ((x_pt - X0_PT) / (X800_PT - X0_PT) * 800.0, (Y0_PT - y_pt) / (Y0_PT - Y30_PT) * 30.0)


def main(pdf: str) -> None:
    import pymupdf
    page = pymupdf.open(pdf)[3]
    drawings = page.get_drawings()
    curves = []
    for i in CURVE_PATHS:
        pts = []
        for item in drawings[i]["items"]:
            for p in item[1:3]:
                pts.append(to_chart(p.x, p.y))
        curves.append(np.array(pts))
    joined = np.vstack([curves[9], curves[10]])       # the 100 C curve is drawn as two paths
    curves = [*curves[:9], joined]
    curves = [c[np.concatenate([[True], np.diff(c[:, 0]) > 1e-6])] for c in curves]
    labels = {int(w[4]): to_chart(w[0], (w[1] + w[3]) / 2) for w in page.get_text("words")
              if 390 < w[0] < 450 and 390 < w[1] < 570 and w[4].isdigit()}
    ends = [c[np.argmax(c[:, 0])] for c in curves]
    match = {rise: int(np.argmin([abs(e[0] - lx) + abs(e[1] - ly) for e in ends])) for rise, (lx, ly) in labels.items()}
    if sorted(match.values()) != list(range(len(curves))):
        raise SystemExit("the curve labels do not pair one to one with the curves")
    rows = []
    for rise in sorted(match):
        c = curves[match[rise]]
        for a in AREAS_MIL2:
            if c[0, 0] <= a <= c[-1, 0]:
                current_a = float(np.interp(a, c[:, 0], c[:, 1]))
                if current_a <= 30.0:
                    rows.append({"rise_c": rise, "area_mil2": a, "current_a": round(current_a, 3)})
    out = Path(__file__).with_name("chart_points.csv")
    with out.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["rise_c", "area_mil2", "current_a"])
        w.writeheader()
        w.writerows(rows)
    print(len(rows), "points written to", out.name)


if __name__ == "__main__":
    main(sys.argv[1])
