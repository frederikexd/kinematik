"""Blind prediction for the IPC-2152 1-oz internal-conductor sizing chart, as printed in Jouppi, 'The Value of
IPC-2152' (IPC APEX 2010, paper S22-03), Figure 4 ('1ozAirIntPoly07').

Inputs read before this file was committed: the paper's text on the test (a 0.070 in polyimide board, no copper
planes, still air, conductors inside the board, IPC-TM-650 2.5.4.1a) and the chart's axes and curve labels (current
0-30 A against cross-section 0-800 sq mil, one curve per rise: 1, 2, 5, 10, 20, 30, 45, 60, 75 and 100 C). The
curves themselves were not read. The model is KinematiK's trace-heating equation as it stands in
suspension/electronics.py (Trace.temp_rise_c); nothing in it is changed for this test.

For each rise and each cross-section from 100 to 800 sq mil in steps of 100, this writes the current KinematiK says
gives that rise. The chart's own current at the same point is read later from the PDF's vector paths (score.py).
"""
import hashlib
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from suspension.electronics import IPC_K, OZ_TO_UM, Trace

RISES_C = (1, 2, 5, 10, 20, 30, 45, 60, 75, 100)          # the chart's curve labels, C
AREAS_MIL2 = tuple(range(100, 801, 100))                  # grid on the chart's x axis, sq mil
MIL_PER_MM = 39.3701                                      # mil per mm


def trace_for_area(area_mil2: float, copper_oz: float = 1.0) -> Trace:
    """A trace of the given cross-section (sq mil); width follows from the 1-oz thickness."""
    thickness_mil = copper_oz * OZ_TO_UM / 1000.0 * MIL_PER_MM
    width_mm = area_mil2 / thickness_mil / MIL_PER_MM
    return Trace(name="chart", net="chart", owner_subsystem="benchmark", width_mm=width_mm,
                 copper_oz=copper_oz, is_external=False)


def current_for_rise_a(area_mil2: float, rise_c: float) -> float:
    """Current (A) at which KinematiK's Trace.temp_rise_c reaches rise_c (C), found by bisection on the model."""
    tr = trace_for_area(area_mil2)
    lo_a, hi_a = 0.0, 1000.0
    for _ in range(200):
        mid_a = 0.5 * (lo_a + hi_a)
        if tr.temp_rise_c(mid_a) < rise_c:
            lo_a = mid_a
        else:
            hi_a = mid_a
    return 0.5 * (lo_a + hi_a)


def main() -> None:
    rows = [{"rise_c": r, "area_mil2": a, "current_a": round(current_for_rise_a(a, r), 4)}
            for r in RISES_C for a in AREAS_MIL2]
    out = {"source": "Jouppi, 'The Value of IPC-2152', IPC APEX 2010, S22-03, Figure 4 (inputs only)",
           "chart": "IPC-2152 baseline: 1 oz, internal, still air, 0.070 in polyimide, no copper planes",
           "model": "suspension/electronics.py Trace.temp_rise_c, k = %.4f, I = k dT^0.44 A^0.725" % IPC_K,
           "units": "rise C, cross-section sq mil, current A",
           "predictions": rows}
    path = Path(__file__).with_name("predictions.json")
    path.write_text(json.dumps(out, indent=1) + "\n")
    print("sha256", hashlib.sha256(path.read_bytes()).hexdigest())


if __name__ == "__main__":
    main()
