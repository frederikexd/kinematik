"""The battery module's structure at 40 g: loads, column strength, and which cross sections to count.

The loads and strengths are compared with the numbers the 2027 SES itself gives (steel tube, v1.2, filled in and
recalculated), with a finite-element column written here (eigenvalue buckling), and with closed forms worked out by hand.
No module has been measured."""
import math

import numpy as np
import pytest

from suspension import module_crush as mc

E_MPA, S_MPA = 15000.0, 150.0
PLATE = mc.flat_plate(70.0, 3.0)
#: material, module kg, direction, modules in a row, columns, area mm², I mm⁴, length mm -> the SES's load and strength (N)
SES = [
    ("G10 / FR4", 12, "longitudinal", 2, 2, 420, 1260.0, 300, 9417.6, 21886.8347),
    ("G10 / FR4", 12, "lateral", 4, 2, 420, 1260.0, 150, 18835.2, 87547.3389),
    ("G10 / FR4", 12, "vertical", 1, 2, 900, 2700.0, 70, 2354.4, 343535.0352),
    ("PC, Makrolon 2405", 9.5, "longitudinal", 1, 4, 300, 625.0, 420, 3727.8, 1342.8033),
    ("PC, Makrolon 2405", 9.5, "lateral", 5, 3, 480, 2560.0, 110, 18639, 50158.3149),
    ("PC, Makrolon 2405", 9.5, "vertical", 2, 6, 400, 533.3333, 75, 3727.8, 53901.1995),
    ("Aluminum 6061-T6, not welded", 11, "longitudinal", 3, 1, 864.0, 789632.0, 350, 12949.2, 206747.8012),
    ("Aluminum 6061-T6, not welded", 11, "lateral", 2, 2, 240, 180.0, 250, 8632.8, 15690.3023),
    ("Aluminum 6061-T6, not welded", 11, "vertical", 1, 1, 1341.0, 5756055.75, 80, 2158.2, 321829.4302),
    ("PEI, Ultem 9085", 7, "longitudinal", 2, 2, 480, 5760.0, 500, 5493.6, 4184.0806),
    ("PEI, Ultem 9085", 7, "lateral", 3, 1, 1400.0, 786666.6667, 200, 8240.4, 54182.6437),
    ("PEI, Ultem 9085", 7, "vertical", 2, 2, 480, 5760.0, 40, 2746.8, 36903.9669),
]


def _fe_buckling_n(e_mpa, i_mm4, length_mm, n=24, held=False):
    """Buckling load (N) of a straight column from beam elements: ends free to rotate, or held rigidly."""
    h, d = length_mm / n, 2 * (n + 1)
    K, G = np.zeros((d, d)), np.zeros((d, d))
    ke = e_mpa * i_mm4 / h ** 3 * np.array([[12, 6 * h, -12, 6 * h], [6 * h, 4 * h * h, -6 * h, 2 * h * h],
                                            [-12, -6 * h, 12, -6 * h], [6 * h, 2 * h * h, -6 * h, 4 * h * h]])
    ge = 1 / (30 * h) * np.array([[36, 3 * h, -36, 3 * h], [3 * h, 4 * h * h, -3 * h, -h * h],
                                  [-36, -3 * h, 36, -3 * h], [3 * h, -h * h, -3 * h, 4 * h * h]])
    for k in range(n):
        s = slice(2 * k, 2 * k + 4)
        K[s, s] += ke
        G[s, s] += ge
    gone = {0, d - 2} | ({1, d - 1} if held else set())
    keep = [j for j in range(d) if j not in gone]
    ev = np.linalg.eigvals(np.linalg.solve(K[np.ix_(keep, keep)], G[np.ix_(keep, keep)]))
    return 1.0 / ev.real.max()


@pytest.mark.parametrize("mat,kg,direction,row,n,area,i_min,length,load,strength", SES)
def test_the_same_numbers_as_the_ses(mat, kg, direction, row, n, area, i_min, length, load, strength):
    r = mc.check_direction(direction, kg, [mc.Section(area, i_min)] * n, length, *mc.MATERIALS_60C[mat], modules_in_row=row)
    assert r.load_n == pytest.approx(load, rel=1e-6) and r.strength_n == pytest.approx(strength, rel=1e-6)
    assert r.columns == n and r.factor == pytest.approx(strength / load, rel=1e-6)


def test_the_rule_loads():
    assert mc.RULE_G == {"longitudinal": 40.0, "lateral": 40.0, "vertical": 20.0} and mc.MODULE_MAX_KG == 12.0
    assert (mc.SES_END_FACTOR, mc.FREE_END_FACTOR) == (0.5, 1.0)
    big = [mc.flat_plate(70, 20)]
    for d, newton in (("longitudinal", 3924.0), ("lateral", 3924.0), ("vertical", 1962.0)):       # 10 kg by hand
        for row in (1, 3):                                                          # the last one takes the push of all
            assert mc.check_direction(d, 10.0, big, 100.0, E_MPA, S_MPA, modules_in_row=row).load_n == pytest.approx(row * newton)


def test_every_material_can_be_used():
    assert len(mc.MATERIALS_60C) == 17 and mc.MATERIALS_60C["G10 / FR4"] == (19800.0, 215.0)
    for e, sy in mc.MATERIALS_60C.values():
        assert 500 < e < 210000 and 10 < sy < 310 and 25 < e / sy < 700


def test_sections_by_hand():
    p = mc.flat_plate(70.0, 6.0)
    assert (p.area_mm2, p.i_min_mm4, p.wall_ratio) == (420.0, pytest.approx(1260.0), 0.0)
    assert mc.flat_plate(6.0, 70.0) == p                                          # it always bends the easy way
    b = mc.hollow_box(150.0, 70.0, 3.0)
    assert b.area_mm2 == pytest.approx(150 * 70 - 144 * 64) and b.wall_ratio == pytest.approx(48.0)
    assert b.i_min_mm4 == pytest.approx((150 * 70 ** 3 - 144 * 64 ** 3) / 12) and mc.hollow_box(70.0, 150.0, 3.0) == b


@pytest.mark.parametrize("length", [250.0, 300.0, 500.0])
@pytest.mark.parametrize("held,k", [(False, 1.0), (True, 0.5)])
def test_a_long_plate_buckles_where_an_independent_solver_says(length, held, k):
    p = mc.flat_plate(70.0, 3.0)
    n, why = mc.column_strength_n(p, length, E_MPA, S_MPA, k)
    assert why == "buckling" and n == pytest.approx(_fe_buckling_n(E_MPA, 157.5, length, held=held), rel=1e-4)


def test_a_short_column_is_crushed_and_the_curve_has_no_step():
    p = mc.flat_plate(70.0, 6.0)
    n, why = mc.column_strength_n(p, 1.0, E_MPA, S_MPA, 1.0)
    assert why == "crushing" and n == pytest.approx(420 * 150, rel=1e-3)
    # where Euler's stress is half the strength, both curves give half the crushing load
    turn = math.sqrt(2 * math.pi ** 2 * E_MPA * 1260.0 / (S_MPA * 420.0))
    (a, wa), (b, wb) = (mc.column_strength_n(p, turn * f, E_MPA, S_MPA, 1.0) for f in (0.9999, 1.0001))
    assert (wa, wb) == ("crushing", "buckling") and a == pytest.approx(31500, rel=1e-3) == b
    # in between: Johnson by hand at 60 mm, below both the crushing and the Euler load
    euler = math.pi ** 2 * E_MPA * 1260.0 / 60.0 ** 2 / 420.0
    j, _ = mc.column_strength_n(p, 60.0, E_MPA, S_MPA, 1.0)
    assert j == pytest.approx(420 * 150 * (1 - 150 / (4 * euler))) and j < min(420 * 150, euler * 420)


def test_thin_box_walls_buckle_before_they_are_crushed_when_asked():
    box = mc.hollow_box(150.0, 70.0, 3.0)
    n, why = mc.column_strength_n(box, 10.0, E_MPA, S_MPA, walls=True)
    wall = 4 * math.pi ** 2 * E_MPA / (12 * 0.91) / 48.0 ** 2                        # 23.5 MPa, by hand
    assert why == "wall buckling" and n == pytest.approx(wall * 1284.0, rel=1e-3) and wall == pytest.approx(23.54, abs=0.01)
    assert mc.column_strength_n(box, 10.0, E_MPA, S_MPA) == (pytest.approx(150 * 1284.0, rel=1e-3), "crushing")   # the SES
    assert mc.column_strength_n(mc.hollow_box(70.0, 70.0, 10.0), 10.0, E_MPA, S_MPA, walls=True)[1] == "crushing"
    assert mc.credited([box] * 2, 10.0, E_MPA, S_MPA, walls=True)[2:] == (pytest.approx(2 * n), "wall buckling")


def test_a_longer_module_is_never_stronger():
    for s in (mc.flat_plate(70.0, 6.0), mc.hollow_box(150.0, 70.0, 3.0)):
        f = [mc.column_strength_n(s, x, E_MPA, S_MPA)[0] for x in np.linspace(5, 3000, 200)]
        assert np.all(np.diff(f) < 0)


@pytest.mark.parametrize("s", [mc.flat_plate(70.0, 6.0), mc.hollow_box(150.0, 70.0, 3.0)])
@pytest.mark.parametrize("load", [0.5, 500.0, 5000.0, 12000.0, 14000.0, 29000.0, 40000.0, 60000.0])
@pytest.mark.parametrize("k", [0.5, 1.0])
def test_the_longest_column_carries_just_the_load(s, load, k):
    x = mc.longest_column_mm(s, load, E_MPA, S_MPA, k)
    assert x > 0 and mc.column_strength_n(s, x, E_MPA, S_MPA, k)[0] == pytest.approx(load, rel=1e-6)


def test_too_weak_at_any_length():
    p = mc.flat_plate(10.0, 1.0)                                                        # 10 mm² x 150 MPa = 1500 N
    assert mc.longest_column_mm(p, 1501.0, E_MPA, S_MPA) == 0.0 and mc.longest_column_mm(p, 1499.0, E_MPA, S_MPA) > 0


def test_columns_count_as_the_smallest_and_small_ones_may_be_left_out():
    big, small, tiny = mc.flat_plate(70.0, 6.0), mc.flat_plate(70.0, 5.0), mc.flat_plate(70.0, 1.0)
    one = {s: mc.column_strength_n(s, 300.0, E_MPA, S_MPA)[0] for s in (big, small, tiny)}
    n, sec, total, _ = mc.credited([big, big], 300.0, E_MPA, S_MPA)
    assert (n, sec) == (2, big) and total == pytest.approx(2 * one[big])
    n, sec, total, _ = mc.credited([big, tiny, big], 300.0, E_MPA, S_MPA)               # counting it would cost strength
    assert (n, sec) == (2, big) and total == pytest.approx(2 * one[big])
    n, sec, total, _ = mc.credited([small, big, big], 300.0, E_MPA, S_MPA)              # 3 weaker ones lose to 2 strong
    assert n == (3 if 3 * one[small] > 2 * one[big] else 2) and total == pytest.approx(max(3 * one[small], 2 * one[big]))
    # area and moment of inertia each come from the smallest, also when that is two different columns
    a, b = mc.Section(100.0, 9000.0), mc.Section(500.0, 8000.0)
    n, sec, _, _ = mc.credited([a, b], 50.0, E_MPA, S_MPA)
    assert (n, sec) == (1, b)
    a = mc.Section(450.0, 9000.0)
    assert mc.credited([a, b], 50.0, E_MPA, S_MPA)[:2] == (2, mc.Section(450.0, 8000.0))


def test_the_example_the_length_and_the_row_decide():
    """12 kg modules, two behind each other: two loose FR4 plates pass in the SES, but not if their ends can rotate. In
    polycarbonate they fail, and a box holds either way."""
    loose, box = [mc.flat_plate(70.0, 6.0)] * 2, [mc.hollow_box(150.0, 70.0, 3.0)]
    fr4, pc = mc.MATERIALS_60C["G10 / FR4"], mc.MATERIALS_60C["PC, Makrolon 2405"]
    r = mc.check_direction("longitudinal", 12.0, loose, 300.0, *fr4, modules_in_row=2)
    assert (round(r.factor, 2), round(r.cautious_factor, 2)) == (2.32, 0.58) and r.limited_by == r.cautious_limited_by == "buckling"
    assert mc.check_direction("longitudinal", 12.0, loose, 300.0, *fr4, modules_in_row=1).factor == pytest.approx(2 * r.factor)
    again = mc.check_direction("longitudinal", 12.0, loose, r.longest_mm, *fr4, modules_in_row=2)
    assert again.factor == pytest.approx(1.0) and r.longest_mm == pytest.approx(300 * math.sqrt(r.factor))
    assert mc.check_direction("longitudinal", 12.0, loose, 300.0, *pc, modules_in_row=2).factor == pytest.approx(0.28, abs=0.005)
    b = mc.check_direction("longitudinal", 12.0, box, 300.0, *fr4, modules_in_row=2)
    assert b.limited_by == "crushing" and b.factor > 20 and b.cautious_limited_by == "wall buckling" and 4 < b.cautious_factor < 5
    assert b.columns == 1 and b.section == box[0] and b.direction == "longitudinal"
    assert b.strength_n == pytest.approx(mc.column_strength_n(box[0], 300.0, *fr4)[0]) == b.factor * b.load_n


@pytest.mark.parametrize("what,call", [
    ("width and thickness", lambda b: mc.flat_plate(b, 3.0)), ("width and thickness", lambda b: mc.flat_plate(70.0, b)),
    ("area and moment of inertia", lambda b: mc.Section(b, 1.0)), ("area and moment of inertia", lambda b: mc.Section(1.0, b)),
    ("wall thickness and the space inside the box", lambda b: mc.hollow_box(70.0, 70.0, b)),
    *[("length, stiffness, strength and end factor",
       lambda b, k=k: mc.column_strength_n(PLATE, *[b if j == k else 1.0 for j in range(4)])) for k in range(4)],
    *[("load, stiffness, strength and end factor",
       lambda b, k=k: mc.longest_column_mm(PLATE, *[b if j == k else 1.0 for j in range(4)])) for k in range(4)],
    *[("mass and number of modules", lambda b, d=d: mc.check_direction("lateral", *d(b)[:1], [PLATE], 100.0, E_MPA, S_MPA,
                                                                       modules_in_row=d(b)[1]))
      for d in (lambda b: (b, 1), lambda b: (9.0, b))]])
@pytest.mark.parametrize("bad", [0.0, -1.0, math.inf, math.nan])
def test_impossible_inputs_are_refused(what, call, bad):
    with pytest.raises(ValueError, match=f"^{what} must be positive$"):
        call(bad)


def test_the_other_refusals():
    with pytest.raises(ValueError, match="^wall thickness and the space inside the box must be positive$"):
        mc.hollow_box(70.0, 6.0, 3.0)
    with pytest.raises(ValueError, match="^at least one cross section is needed$"):
        mc.credited([], 100.0, E_MPA, S_MPA)
    with pytest.raises(ValueError, match="^direction must be one of longitudinal, lateral, vertical$"):
        mc.check_direction("forward", 10.0, [PLATE], 100.0, E_MPA, S_MPA, modules_in_row=1)
    thin = mc.flat_plate(0.5, 0.4)                                                     # small is fine, zero is not
    assert mc.check_direction("lateral", 0.01, [thin], 0.5, 0.9, 0.9, modules_in_row=1).factor > 0
    assert mc.hollow_box(3.0, 2.5, 0.5).area_mm2 == pytest.approx(7.5 - 3.0)
