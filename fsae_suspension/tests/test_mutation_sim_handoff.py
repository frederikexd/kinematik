"""Characterization suite for suspension/sim_handoff.py (mutation gate); see tests/_golden.py. Plates on several
patterns and hole sizes, the flange and box candidates, odd candidates (no meta, starter-only outlines, a thickness
key, holes that match no thread), each through the section, its bolt inference, pattern phrase, mesh shortlist,
named selections, study, trust map, manifest, DXF (every group-code pair) and bundle (every member)."""
import hashlib
import io
import sys
import zipfile
from pathlib import Path

from suspension import sim_handoff as sh
from tests._golden import plain
from tests._golden_lazy import check_lazy

sys.path.insert(0, str(Path(__file__).parent))
from test_sim_handoff import _box_candidate, _flange_candidate, _plate_candidate, _rect  # noqa: E402


def _try(fn, *a, **kw):
    try:
        return plain(fn(*a, **kw))
    except (ValueError, KeyError, TypeError, AttributeError) as e:
        return {"raised": type(e).__name__, "message": str(e)}


def _candidates():
    c = {"plate3": _plate_candidate(), "plate4": _plate_candidate(pcd=70.0, n=4, hole=6.4, plate=100.0),
         "plate6": _plate_candidate(pcd=110.0, n=6, hole=10.5, plate=150.0),
         "plate2": _plate_candidate(pcd=50.0, n=2, hole=13.0, plate=80.0),
         "plate_odd_hole": _plate_candidate(hole=7.1), "flange": _flange_candidate(), "box": _box_candidate()}
    p = _plate_candidate()
    p["meta"] = {"Plate thickness (mm)": 6.0, "Design load (N)": 9000.0, "Material": "4130 steel"}
    c["thick"] = p
    p = _plate_candidate()
    p["meta"] = {}
    c["nometa"] = p
    p = _plate_candidate()
    p["meta"] = {"Extrude depth": 12.0, "Max load": "n/a", "Material": "unobtainium"}
    c["oddmeta"] = p
    c["outline_only"] = {"label": "Bracket", "meta": {"Envelope (mm)": 60.0},
                         "dxf_kwargs": {"polylines": [{"pts": _rect(60.0, 40.0), "closed": True},
                                                      {"pts": _rect(10.0, 10.0, 25.0, 15.0), "closed": True},
                                                      {"pts": [(0.0, 0.0), (5.0, 5.0)], "closed": False}]}}
    c["bore"] = {"label": "Motor register", "meta": {"Bore (mm)": 75.0},
                 "dxf_kwargs": {"polylines": [{"pts": _rect(140.0, 140.0, -70.0, -70.0), "closed": True}],
                                "circles": [{"c": (0.0, 0.0), "r": 37.5}, {"c": (55.0, 55.0), "r": 4.2},
                                            {"c": (-55.0, 55.0), "r": 4.2}]}}
    c["empty"] = {"label": "Nothing", "meta": {}, "dxf_kwargs": {}}
    import datetime
    c["unicode_meta"] = {"meta": {"Material": "Inconel® 718", "Made": datetime.date(2026, 1, 2), "Thickness (mm)": 0.5,
                                  "Envelope (mm)": 5000.0},
                         "dxf_kwargs": {"polylines": [{"pts": _rect(100.0, 80.0)},
                                                      {"pts": _rect(70.0, 65.0, 10.0, 5.0), "closed": True}],
                                        "circles": [{"c": (50.0, 40.0), "r": 0.5}]}}
    c["touching_cavity"] = {"label": "Frame", "meta": {"Extrude depth": -2.0},
                            "dxf_kwargs": {"polylines": [{"pts": _rect(100.0, 80.0), "closed": True},
                                                         {"pts": _rect(99.5, 40.0, 0.0, 20.0), "closed": True}]}}
    return c


def _dxf(b):
    lines = b.decode("utf-8", "replace").splitlines()
    return {"n": len(lines), "sha": hashlib.sha256(b).hexdigest()[:20], "head": lines[:40]}


def _bundle(b):
    z = zipfile.ZipFile(io.BytesIO(b))
    return {n: [hashlib.sha256(z.read(n)).hexdigest()[:16], z.getinfo(n).compress_type] for n in sorted(z.namelist())}


def _everything():
    for d in (3.4, 4.5, 5.5, 6.4, 6.6, 8.4, 9.0, 10.5, 11.0, 13.0, 13.5, 17.5, 2.0, 25.0, 75.0, 0.0, -1.0):
        for grade in ("8.8", "10.9", "12.9", "A2-70"):
            yield f"bolt.{d}.{grade}", _try(sh.infer_bolt, d, grade)
    yield "bolt.preload", _try(sh.infer_bolt, 8.4, "10.9", preload_fraction=0.75, nut_factor=0.15)
    for k, cand in _candidates().items():
        sec = sh.section_from_candidate("suspension", cand)
        r = {"sec": _try(lambda: sec)}
        for attr in ("bbox", "width_mm", "height_mm", "max_dim_mm", "area_mm2", "bore", "digest"):
            r[attr] = _try(lambda a=attr: (lambda v: v() if callable(v) else v)(getattr(sec, a)))
        r["groups"] = [[_try(lambda g=g: g.selection() if callable(g.selection) else g.selection),
                        _try(g.as_dict), _try(sh.pattern_phrase, g)]
                       for g in getattr(sec, "fastener_groups", None) or getattr(sec, "groups", None) or []]
        mesh = sh.mesh_shortlist(sec)
        r["mesh"] = plain(mesh.as_dict())
        r["mesh_rows"] = plain(sh.mesh_rows(mesh))
        r["named"] = _try(sh.named_selections, sec)
        r["study"] = _try(lambda: sh.study_spec(sec).as_dict())
        r["trust"] = _try(sh.trust_map, sec)
        r["manifest"] = _try(sh.handoff_manifest, sec, "FR-26")
        r["dxf"] = _try(lambda: _dxf(sh.section_dxf(sec)))
        r["bundle"] = _try(lambda: _bundle(sh.bundle_bytes(sec, "FR-26")))
        r["handoff"] = _try(lambda: {k2: (v2 if not isinstance(v2, bytes) else _bundle(v2) if v2[:2] == b"PK" else hashlib.sha256(v2).hexdigest()[:16])
                                     for k2, v2 in sh.handoff_for_candidate("aero", cand, "T1").items()})
        yield f"cand.{k}", r
    yield "consts", [sh.SCHEMA, sh.DISCLAIMER]
    blank = sh.handoff_for_candidate("aero", _plate_candidate(), "")
    yield "handoff.blank_tag", [blank["manifest"], _bundle(blank["bundle"])]
    for pf, nf in ((None, None), (0.0, 0.0), (0.5, 0.3)):
        yield f"bolt.defaults.{pf}.{nf}", _try(sh.infer_bolt, 8.4, "10.9", preload_fraction=pf, nut_factor=nf)
    for d in (6.65, 6.66, 7.1234, 8.4004):
        yield f"bolt.edge.{d}", _try(sh.infer_bolt, d)


def test_every_candidate_through_the_handoff():
    check_lazy("sim_handoff", _everything())


def _sec(outer=None, holes=(), **kw):
    return sh.Section(label=kw.pop("label", "S"), subsystem="s", outer=sh.Loop(outer) if outer else None, cavities=[],
                      holes=list(holes), fastener_groups=[], meta={}, notes=[], **kw)


def _helpers():
    """The geometry and text helpers on inputs the candidates never produce."""
    yield "ascii", sh._ascii("⌀8 × 2·5 — 3–4 ’q“r” 90° ±1 m² m³ 5µm 10Ω é")
    yield "slug.long", sh._slug("a" * 60)
    yield "dseg2", [sh._dist_point_segment(p, (1.0, 2.0), (5.0, 3.0)) for p in ((3.0, 7.0), (-2.0, 1.0), (9.0, 4.0))]
    yield "ascii.none", [sh._ascii(None), sh._ascii(12), sh._slug(""), sh._slug("Ä" * 60), sh._slug("A B--c")]
    yield "num", [sh._num(v) for v in ("3.5", "x", None, float("nan"), float("inf"), 2)]
    yield "floor", [sh._floor_to(v) for v in (0.0, -1.0, float("nan"), 0.0004, 1.23456, 7.0)] + [sh._floor_to(1.23456, 1)]
    yield "pts", plain(sh._pts([(0, 0), ("a", 1), (float("nan"), 2), (3, float("inf")), [4, 5], None, (6,)]))
    tri, sq = [(0.0, 0.0), (4.0, 0.0), (0.0, 3.0)], [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)]
    yield "area", [sh._area(tri), sh._area(tri[::-1]), sh._area(tri[:2]), sh._area([]), sh._area(sq)]
    yield "centroid", [sh._centroid([]), sh._centroid(tri), sh._centroid([(1.0, 2.0)])]
    yield "dseg", [sh._dist_point_segment(p, (0.0, 0.0), (4.0, 0.0)) for p in ((2.0, 3.0), (-3.0, 4.0), (7.0, 4.0))] + [
        sh._dist_point_segment((3.0, 4.0), (1.0, 1.0), (1.0, 1.0))]
    yield "dpoly", [sh._dist_point_polygon((5.0, 5.0), sq), sh._dist_point_polygon((5.0, 5.0), [(0.0, 0.0)]),
                    sh._dist_point_polygon((15.0, 5.0), sq)]
    import math
    circ = [(10 * math.cos(math.radians(a)), 10 * math.sin(math.radians(a))) for a in (0, 120, 240)]
    for name, c in (("circ3", circ), ("rect", [(0, 0), (30, 0), (30, 20), (0, 20)]), ("square", sq),
                    ("uneven", [(10, 0), (0, 10), (-10, 0)]), ("two", [(0, 0), (40, 10)]), ("line3", [(0, 0), (5, 1), (9, 3)]),
                    ("one", [(5, 5)]), ("five", [(0, 0), (1, 0), (2, 0), (3, 0), (4, 1)]),
                    ("big_r", [(500 * math.cos(math.radians(a)), 500 * math.sin(math.radians(a)) + 2.4 * (a == 0))
                               for a in (0, 90, 180, 270)])):
        r = sh._classify_pattern([(float(x), float(y)) for x, y in c])
        g = sh.FastenerGroup("g", r["pattern"], len(c), 6.4, r["pcd_mm"], r["pitch_x_mm"], r["pitch_y_mm"], r["centre"],
                             sh.infer_bolt(6.4))
        yield f"pattern.{name}", [plain(r), sh.pattern_phrase(g), plain(g.as_dict())]
    plate = [(-50.0, -50.0), (50.0, -50.0), (50.0, 50.0), (-50.0, 50.0)]
    H = sh.Hole
    for name, sec in (
            ("bare", _sec()),
            ("flat", _sec([(0.0, 0.0), (100.0, 0.0), (100.0, 0.0)])),
            ("thin_unbolted", _sec(plate, extrude_mm=3.0)),
            ("thin_edge", _sec(plate, extrude_mm=5.0)),
            ("thick", _sec(plate, extrude_mm=40.0, wall_mm=4.0)),
            ("holes", _sec(plate, [H((0.0, 0.0), 30.0, sh.ROLE_HOLE_BORE), H((35.0, 0.0), 6.4), H((-35.0, 0.0), 6.4)],
                           extrude_mm=8.0)),
            ("touching", _sec(plate, [H((0.0, 0.0), 10.0), H((10.0, 0.0), 10.0)], extrude_mm=8.0)),
            ("tiny", _sec([(0.0, 0.0), (0.4, 0.0), (0.4, 0.4), (0.0, 0.4)], [H((0.2, 0.2), 0.05)], extrude_mm=0.3))):
        m = sh.mesh_shortlist(sec)
        yield f"mesh.{name}", [plain(m.as_dict()), sh._min_ligament_mm(sec), plain(sh.mesh_rows(m))]
    for name, holes in (("central", [H((0.0, 0.0), 30.0), H((35.0, 0.0), 6.4), H((-35.0, 0.0), 6.4),
                                     H((0.0, 35.0), 6.4)]),
                        ("offcentre", [H((5.0, 0.0), 30.0), H((35.0, 0.0), 6.4), H((-35.0, 0.0), 6.4)]),
                        ("equal", [H((0.0, 0.0), 6.4), H((35.0, 0.0), 6.4)]),
                        ("lone", [H((20.0, 20.0), 9.0)])):
        sec = _sec(plate, holes, extrude_mm=6.0)
        sh._resolve_roles(sec)
        yield f"roles.{name}", plain([[h.c, h.d_mm, h.role, h.group] for h in sec.holes] +
                                     [g.as_dict() for g in sec.fastener_groups])
    for name, cand in (("legacy", {"label": "", "profile_mm": _rect(40.0, 30.0)}),
                       ("plain_lists", {"label": None, "dxf_kwargs": {"polylines": [_rect(40.0, 30.0)],
                                                                      "circles": [{"c": (20.0, 15.0), "r": 0.0},
                                                                                  {"c": (float("nan"), 1.0), "r": 2.0},
                                                                                  {"c": (10.0, 10.0), "r": 3.3}]}}),
                       ("open", {"label": "Ω bracket", "dxf_kwargs": {"polylines": [
                           {"pts": _rect(40.0, 30.0), "closed": False}, {"pts": _rect(60.0, 50.0, -10.0, -10.0)}]}})):
        for sub in ("", "  ", None, "chassis"):
            sec = sh.section_from_candidate(sub, cand)
            yield f"cand2.{name}.{sub}", [sec.label, sec.subsystem, sec.wall_mm, sec.extrude_mm, sec.extrude_source,
                                          plain(sec.outer.pts if sec.outer else None), len(sec.cavities),
                                          plain([[h.c, h.d_mm, h.role] for h in sec.holes]), sh.handoff_manifest(sec)]
    yield "study.targets", [plain(sh.study_spec(_sec(plate, extrude_mm=6.0)).as_dict())]
    G = sh.FastenerGroup("G1", "circular", 3, 6.4, 70.0, 0.0, 0.0, (0.0, 0.0), sh.infer_bolt(6.4))
    grouped = sh.Section(label="g", subsystem="s", outer=sh.Loop(plate), cavities=[],
                         holes=[H((20.0, 0.0), 6.4, sh.ROLE_HOLE_BORE)], fastener_groups=[G], meta={}, notes=[],
                         extrude_mm=3.0)
    for name, sec in (
            ("holes_only", _sec(None, [H((-20.0, -10.0), 4.0), H((30.0, 25.0), 4.0)], extrude_mm=5.0)),
            ("vertical", _sec([(0.0, 0.0), (0.0, 80.0), (0.0, 80.0)], extrude_mm=5.0)),
            ("sub_mm", _sec([(0.0, 0.0), (0.6, 0.0), (0.6, 0.5), (0.0, 0.5)], wall_mm=0.5, extrude_mm=0.03)),
            ("micro_hole", _sec(plate, [H((0.0, 0.0), 0.0005)], extrude_mm=0.002)),
            ("grouped_bores", grouped),
            ("two_pt_outer", _sec([(0.0, 0.0), (50.0, 0.0)], [H((10.0, 20.0), 4.0)], extrude_mm=5.0)),
            ("three_holes", _sec(plate, [H((10.0, 20.0), 4.0), H((40.0, -5.0), 6.0), H((-30.0, 15.0), 3.0)],
                                 extrude_mm=6.0))):
        m = sh.mesh_shortlist(sec)
        yield f"mesh2.{name}", [plain(m.as_dict()), sh._min_ligament_mm(sec)]
    shifted = [(x + 100.0, y + 50.0) for x, y in [(-30.0, -30.0), (30.0, -30.0), (30.0, 30.0), (-30.0, 30.0)]]
    for name, sec in (
            ("offset_tol", _sec(shifted, [H((101.5, 50.0), 20.0), H((85.0, 35.0), 4.0), H((115.0, 35.0), 4.0),
                                          H((115.0, 65.0), 4.0)], extrude_mm=6.0)),
            ("no_outer", _sec(None, [H((1.5, 0.0), 20.0), H((-30.0, 0.0), 4.0), H((30.0, 0.0), 4.0)])),
            ("lone_small", _sec(plate, [H((0.0, 0.0), 1.2)], extrude_mm=6.0)),
            ("dominant_edge", _sec(plate, [H((0.0, 0.0), 9.6), H((35.0, 0.0), 6.4), H((-35.0, 0.0), 6.4)],
                                   extrude_mm=6.0)),
            ("same_d_three", _sec(plate, [H((0.0, 30.0), 5.0), H((30.0, 0.0), 5.0), H((-30.0, -5.0), 5.0)],
                                  extrude_mm=6.0))):
        sh._resolve_roles(sec)
        yield f"roles2.{name}", plain([[h.c, h.d_mm, h.role, h.group] for h in sec.holes] +
                                      [g.as_dict() for g in sec.fastener_groups])
    yield "pattern.empty", _try(sh._classify_pattern, [])
    odd = sh.Section(label="odd", subsystem="s", outer=sh.Loop([(0.12345, 0.23456), (50.98765, 0.23456),
                                                                (50.98765, 40.54321), (0.12345, 40.54321)]),
                     cavities=[], holes=[H((10.12345, 20.54321), 6.43219)],
                     fastener_groups=[sh.FastenerGroup("G1", "rectangular", 4, 6.4321, 0.0, 12.3456, 7.6543, (1.0, 2.0),
                                                       sh.infer_bolt(6.4321))],
                     meta={}, notes=[], wall_mm=1.23456, extrude_mm=2.34567)
    yield "manifest.digits", [sh.handoff_manifest(odd, "T"), plain(odd.fastener_groups[0].as_dict())]
    for name, sec in (("wall_sub1", _sec(plate, wall_mm=0.5, extrude_mm=5.0)),
                      ("zero_hole", _sec(plate, [H((0.0, 0.0), 0.0), H((20.0, 0.0), 5.0)], extrude_mm=5.0)),
                      ("thin_sub1", _sec(plate, extrude_mm=0.5))):
        yield f"mesh3.{name}", plain(sh.mesh_shortlist(sec).as_dict())
    deg = math.radians
    bow = _sec([(0.0, 0.0), (10.0, 10.0), (10.0, 0.0), (0.0, 10.0)], extrude_mm=5.0)
    tiny = _sec([(0.0, 0.0), (0.6, 0.0), (0.6, 0.5), (0.0, 0.5)], extrude_mm=0.3)
    yield "mesh4", [plain(sh.mesh_shortlist(bow).as_dict()),
                    plain(sh.mesh_shortlist(_sec(plate, [H((0.0, 0.0), 0.0005)], extrude_mm=5.0)).as_dict())]
    yield "dxf.tiny", hashlib.sha256(sh.section_dxf(tiny)).hexdigest()[:20]
    yield "study.bare", [_try(lambda: sh.study_spec(_sec()).as_dict()), _try(lambda: sh.study_spec(bow).as_dict())]
    yield "bolt.more", [_try(sh.infer_bolt, d) for d in (9.25, 6.5, 8.7, 41.98765)]
    nofit = sh.FastenerGroup("G", "circular", 3, 7.0, 50.0, 0.0, 0.0, (0.0, 0.0), {"nominal": None})
    yield "phrase.nofit", _try(sh.pattern_phrase, nofit)
    for name, c in (("r100_spread", [(101.6, 0.0)] + [(100 * math.cos(deg(a)), 100 * math.sin(deg(a)))
                                                       for a in (120, 240)]),
                    ("spread_1_8", [(10 * math.cos(deg(a)), 10 * math.sin(deg(a))) for a in (0, 120, 240.9)]),
                    ("sub_unit_y", [(0.0, 0.2), (30.0, 0.0), (30.0, 20.0), (0.0, 20.0)])):
        yield f"pattern3.{name}", plain(sh._classify_pattern([(float(x), float(y)) for x, y in c]))
    big = [(-100.0, -100.0), (100.0, -100.0), (100.0, 100.0), (-100.0, 100.0)]
    ring = [H((60.0, 0.0), 6.0), H((-60.0, 0.0), 6.0), H((0.0, 60.0), 6.0)]
    for name, sec in (("near_dup_d", _sec(plate, [H((20.0, 0.0), 6.401), H((-20.0, 0.0), 6.404), H((0.0, 20.0), 6.403)],
                                          extrude_mm=6.0)),
                      ("no_outer_y", _sec(None, [H((0.0, 1.5), 20.0), H((-30.0, 0.0), 4.0), H((30.0, 0.0), 4.0)])),
                      ("wide_tol", _sec(big, [H((3.0, 0.0), 20.0)] + ring, extrude_mm=6.0)),
                      ("small_centre", _sec(big, [H((0.0, 0.0), 3.0)] + ring, extrude_mm=6.0)),
                      ("exact_1_5", _sec(big, [H((0.0, 0.0), 9.0)] + ring, extrude_mm=6.0)),
                      ("twice", _sec(big, [H((0.0, 0.0), 12.0)] + ring, extrude_mm=6.0))):
        sh._resolve_roles(sec)
        yield f"roles3.{name}", plain([[h.c, h.d_mm, h.role, h.group] for h in sec.holes])
    for name, cand in (("offset_outer", {"label": "Off", "dxf_kwargs": {"polylines": [
                           {"pts": _rect(100.0, 80.0, 5.0, 7.0), "closed": True},
                           {"pts": _rect(60.0, 50.0, 20.0, 15.0), "closed": True}]}}),
                       ("envelope_only", {"label": "Env", "meta": {"Envelope (mm)": 5000.0},
                                          "dxf_kwargs": {"polylines": [{"pts": _rect(100.0, 80.0), "closed": True}]}})):
        sec = sh.section_from_candidate("chassis", cand)
        yield f"cand3.{name}", [sec.wall_mm, sec.extrude_mm, sec.extrude_source]
    deg = math.radians
    for name, c in (("small_circle", [(0.5 * math.cos(deg(a)), 0.5 * math.sin(deg(a))) for a in (0, 120, 240)]),
                    ("spread_r", [(10.5, 0.0), (10 * math.cos(deg(120)), 10 * math.sin(deg(120))),
                                  (10 * math.cos(deg(240)), 10 * math.sin(deg(240)))]),
                    ("near_uniform", [(10 * math.cos(deg(a)), 10 * math.sin(deg(a))) for a in (0, 120, 241.5)]),
                    ("fourth_decimal", [(0.0, 0.0), (30.0004, 0.0), (30.0, 20.0), (0.0, 20.0004)]),
                    ("sub_unit", [(0.2, 0.0), (30.0, 0.0), (30.0, 20.0), (0.4, 20.0)])):
        yield f"pattern2.{name}", plain(sh._classify_pattern([(float(x), float(y)) for x, y in c]))


def test_the_helpers_on_odd_inputs():
    check_lazy("sim_handoff_helpers", _helpers())
