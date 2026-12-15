"""OptimumK suspension exports: the side-by-side layout, OptimumK's own point names, the declared unit, the Wheels
block, the rocker axis given as a second point and the pushrod's body, read so that the link forces from the import
equal those from the geometry typed in directly. Made-up geometry (KinematiK's default corner), never a team's."""
import dataclasses
import io

import numpy as np
import openpyxl
import pytest
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).parent))

from suspension import hardpoint_import as hi
from suspension import loadpath as lp
from suspension import optimumk_export as ok
from suspension.kinematics import Hardpoints, SuspensionKinematics

IN = 25.4
X_WC = 62.0
HP = Hardpoints.default()
NAMES = {"CHAS_LowFor": "lower_front_inner", "CHAS_LowAft": "lower_rear_inner", "CHAS_UppFor": "upper_front_inner",
         "CHAS_UppAft": "upper_rear_inner", "UPRI_LowPnt": "lower_outer", "UPRI_UppPnt": "upper_outer",
         "CHAS_TiePnt": "tie_rod_inner", "UPRI_TiePnt": "tie_rod_outer"}
PUSH = {"NSMA_PPAttPnt_L": "pushrod_outer", "CHAS_AttPnt_L": "spring_inner", "CHAS_RocPiv_L": "rocker_pivot",
        "ROCK_RodPnt_L": "rocker_pushrod", "ROCK_CoiPnt_L": "rocker_spring"}


def _iso(v, side):        # KinematiK right corner (mm) -> OptimumK ISO (in), either side
    x, y, z = (float(c) for c in v)
    return [X_WC - x / IN, (-y if side == "right" else y) / IN, z / IN]


def _row(name, key):
    r, left = _iso(getattr(HP, key), "right"), _iso(getattr(HP, key), "left")
    return [None, name, *left, None, *r]


def _workbook(attach="LowerAArm", ubar=False, unit="inch") -> bytes:
    wb = openpyxl.Workbook()
    ws = wb.active
    ws.title = "Front Suspension"
    scale = 1.0 if unit == "inch" else IN
    rows = [[None, "Name:", "Test Front"], ["User Options", "Length", unit, "in"],
            ["Double A-Arm", "Point Name", "Left", None, None, None, "Right"],
            [None, None, "X", "Y", "Z", None, "X", "Y", "Z"]]
    rows += [_row(n, k) for n, k in NAMES.items()]
    rows += [["Push Pull", "Point Name", "Left", None, None, None, "Right"], [None, None, "X", "Y", "Z", None, "X", "Y", "Z"]]
    rows += [_row(n, k) for n, k in PUSH.items()]
    axis_pt = np.asarray(HP.rocker_pivot) + 70.0 * np.asarray(HP.rocker_axis) / np.linalg.norm(HP.rocker_axis)
    rows.append([None, "CHAS_RocAxi_L", *_iso(axis_pt, "left"), None, *_iso(axis_pt, "right")])
    if ubar:
        rows += [["U-Bar", "Point Name", "Left", None, None, None, "Right"], [None, None, "X", "Y", "Z", None, "X", "Y", "Z"],
                 [None, "UBAR_AttPnt_L", 1.0, 9.0, 15.0, None, 1.0, -9.0, 15.0]]
    rows += [["Wheels", "Point Name", "Left", None, None, None, "Right"],
             [None, "Half Track", HP.wheel_center[1] / IN, None, None, None, HP.wheel_center[1] / IN],
             [None, "Longitudinal Offset", X_WC, None, None, None, X_WC],
             [None, "Tire Diameter", 2 * HP.wheel_center[2] / IN, None, None, None, 2 * HP.wheel_center[2] / IN],
             ["Attachment", "Element", None, "Attached To"], [None, "Push Pull", "NSMA_PPAttPnt", "Double A-Arm", attach]]
    for r in rows:
        ws.append([c * scale if isinstance(c, float) and unit != "inch" and r[0] != "User Options" else c for c in r])
    buf = io.BytesIO()
    wb.save(buf)
    return buf.getvalue()


def _hp():   # the default corner, with the contact patch under the wheel centre as OptimumK places it
    return dataclasses.replace(HP, contact_patch=np.array([0.0, HP.wheel_center[1], 0.0]))


def _import(corner="FR", **kw):
    data = _workbook(**kw)
    pts, hint = hi.parse_tabular(data, "front.xlsx")
    groups = hi.group_corners(pts)
    return hi.build_result(hi.points_for_corner(groups, corner), header_hint=hint, corner=corner), data


def test_reads_both_sides_tags_the_front_corners_and_the_declared_unit():
    data = _workbook()
    pts, hint = hi.parse_tabular(data, "front.xlsx")
    assert hint == "in"
    groups = hi.group_corners(pts)
    assert {"FL", "FR"} <= set(groups) and len(groups["FL"]) == len(groups["FR"]) == 16
    assert all(p.name.endswith(("front left", "front right")) for p in pts)
    first = next(p for p in pts if p.name == "CHAS_LowFor front left")
    assert (first.sheet, first.row) == ("Front Suspension", 4)
    assert all(p.sheet == "Front Suspension" for p in pts)


def test_every_point_maps_with_the_wheel_and_the_rocker_axis():
    res, _ = _import()
    want = _hp()
    assert not res.unmapped and not res.ambiguous
    for key in [*NAMES.values(), *PUSH.values(), "wheel_center", "contact_patch"]:
        assert res.mapped[key] == pytest.approx(list(getattr(want, key)), abs=1e-6), key
    axis = np.asarray(HP.rocker_axis) / np.linalg.norm(HP.rocker_axis)
    assert res.mapped["rocker_axis"] == pytest.approx(list(axis), abs=1e-9)
    assert any("direction" in w for w in res.warnings)


def test_the_left_corner_mirrors_onto_the_same_geometry():
    left, _ = _import("FL")
    right, _ = _import("FR")
    assert left.mirrored and not right.mirrored
    for k in right.mapped:
        assert left.mapped[k] == pytest.approx(right.mapped[k], abs=1e-6), k


def test_link_forces_from_the_import_equal_the_geometry_typed_in():
    res, data = _import(attach="UpperAArm")
    assert ok.settings_from_file(data, "front.xlsx") == {"pushrod_attach": "upper"}
    kw = {f.name: getattr(HP, f.name) for f in dataclasses.fields(HP)}
    kw.update({k: np.array(v) for k, v in res.mapped.items()}, **ok.settings_from_file(data, "front.xlsx"))
    direct = dataclasses.replace(_hp(), pushrod_attach="upper")
    wl = lp.WheelLoad(Fx=900.0, Fy=-1500.0, Fz=1300.0, Mz=-20000.0, M_wc_extra=(15000.0, 8000.0, 0.0))
    got = []
    for hp in (Hardpoints(**kw), direct):
        kin = SuspensionKinematics(hp)
        got.append(lp.solve_member_forces(kin, kin.solve_at_travel(0.0), wl).forces)
    for m in ("UF", "UR", "LF", "LR", "TR", "PR"):
        assert got[0][m] == pytest.approx(got[1][m], rel=1e-6, abs=1e-6), m


@pytest.mark.parametrize("body,want", [("LowerAArm", "lower"), ("UpperAArm", "upper"), ("Upright", "upright")])
def test_pushrod_body_from_the_attachment_table(body, want):
    assert ok.settings_from_file(_workbook(attach=body), "front.xlsx") == {"pushrod_attach": want}


def test_millimetre_export_reads_in_millimetres():
    data = _workbook(unit="mm")
    pts, hint = hi.parse_tabular(data, "front.xlsx")
    assert hint == "mm"
    res = hi.build_result(hi.points_for_corner(hi.group_corners(pts), "FR"), header_hint=hint, corner="FR")
    assert res.mapped["upper_outer"] == pytest.approx(list(HP.upper_outer), abs=1e-6)


def test_points_kinematik_cannot_model_are_listed_not_guessed():
    res, _ = _import(ubar=True)
    assert [p.name for p in res.unmapped] == ["UBAR_AttPnt_L front right"]


def test_generic_tables_are_not_read_as_optimumk():
    from test_hardpoint_import import OPTIMUMK_CSV
    rows = [("csv", r) for r in __import__("csv").reader(io.StringIO(OPTIMUMK_CSV.decode()))]
    assert not ok.is_export(rows)
    assert ok.settings_from_file(b"name,x,y,z\nwheel centre,0,600,228\n", "a.csv") == {}
    assert ok.settings_from_file(b"not a workbook", "a.xlsx") == {}


def test_names_and_rocker_axis_edge_cases():
    assert ok.key_for("CHAS_LowFor front right") == "lower_front_inner"
    assert ok.key_for("NSMA_PPAttPnt_L rear left") == "pushrod_outer"
    assert ok.key_for("UBAR_AttPnt_L front right") is None
    w = []
    conv, raw = {"rocker_axis_point": [1.0, 2.0, 3.0]}, {"rocker_axis_point": "p"}
    ok.set_rocker_axis(conv, raw, w)
    assert "rocker_axis" not in conv and "without the rocker pivot" in w[0]
    w = []
    conv = {"rocker_axis_point": [1.0, 2.0, 3.0], "rocker_pivot": [1.0, 2.0, 3.0]}
    ok.set_rocker_axis(conv, {"rocker_axis_point": "p"}, w)
    assert "rocker_axis" not in conv and "sits on the rocker pivot" in w[0]
