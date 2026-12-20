"""Blind prediction: lift-curve slope of the wings of NACA TN 2445 (Purser and Spearman, Langley 7- by 10-foot tunnel),
with KinematiK's vortex lattice, through the frozen tapered-wing model of benchmarks/published_naca_tn1671/predict.py
(slope_per_deg, unchanged, checksum in REGISTRATION.md).

Read before predicting: the summary, the MODELS section, the figure captions and Figure 2 (plan forms and dimensions),
which give each model's quarter-chord sweep, aspect ratio and lambda (root chord / tip chord, so taper = 1/lambda). No
result figure, table or discussion was read before this file and predictions.json were committed.

Excluded before predicting: model 5 (tips cut normal to the leading edge) and model 6 (a cranked wing), which are not
straight-tapered plan forms. Model 19, a triangle (tip chord 0), is computed with taper 0.01.
"""
import hashlib
import importlib.util
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
_spec = importlib.util.spec_from_file_location("tn1671", HERE.parent / "published_naca_tn1671" / "predict.py")
tn1671 = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(tn1671)

# model: (quarter-chord sweep deg, aspect ratio, lambda = root/tip), from Figure 2
MODELS = {
    1: (60.0, 2.62, 1.0), 2: (60.0, 1.49, 1.0), 3: (60.0, 3.0, 1.0), 4: (60.0, 1.5, 1.0),
    7: (55.8, 2.08, 2.45), 8: (37.5, 3.0, 2.04), 9: (37.5, 3.0, 0.617), 10: (30.0, 5.2, 1.0), 11: (30.0, 4.5, 1.0),
    12: (14.04, 6.0, 3.0), 13: (6.34, 6.0, 5.0), 14: (0.0, 6.0, 1.0), 15: (0.0, 6.0, 1.0), 16: (0.0, 3.0, 1.0),
    17: (0.0, 3.0, 1.0), 18: (0.0, 3.0, 1.0), 19: (0.0, 3.0, None), 20: (0.0, 1.27, 1.0),
    21: (-30.0, 5.2, 1.0), 22: (-30.0, 4.5, 1.0), 23: (-30.0, 3.59, 1.0), 24: (-30.0, 3.61, 2.85),
    25: (-30.0, 3.55, 4.24), 26: (-45.0, 2.1, 1.0), 27: (-46.6, 2.09, 2.47), 28: (-45.0, 2.1, 3.88),
    29: (-60.0, 3.0, 1.0), 30: (-60.0, 1.5, 1.0),
}


def taper(lam):
    return 0.01 if lam is None else 1.0 / lam


if __name__ == "__main__":
    preds = {}
    for m, (sw, ar, lam) in MODELS.items():
        preds[str(m)] = {"sweep_qc_deg": sw, "aspect_ratio": ar, "taper": round(taper(lam), 4),
                         "lift_slope_per_deg": round(tn1671.slope_per_deg(ar, sw, taper(lam)), 5)}
        print(m, preds[str(m)], flush=True)
    out = {"source": "NACA TN 2445, Purser and Spearman, 1951; plan forms from its Figure 2",
           "model": "benchmarks/published_naca_tn1671/predict.py slope_per_deg, unchanged",
           "excluded_before_predicting": {"5": "tips cut normal to the leading edge", "6": "cranked plan form"},
           "lift_slope_per_deg": preds}
    txt = json.dumps(out, indent=1) + "\n"
    (HERE / "predictions.json").write_text(txt)
    print("sha256", hashlib.sha256(txt.encode()).hexdigest())
