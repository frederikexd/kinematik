"""electronics: traces on a board without a copper plane (Adam 2004's fin), and pcb_doctor's search for one."""
import math

import pytest

from suspension import electronics as el, pcb_doctor as pd
from suspension.interfaces import Severity


def _by_hand(rise, w_mm, t_mm, ta=20.0, board=1.6):
    """Current (A): I2 rho / (w t) = rise x (2 h w + 2 sqrt(2 h k D)), everything written out."""
    h = 4 * 0.9 * 5.67e-8 * (ta + 273.15 + rise / 4) ** 3 + 1.32 * (rise / 2 / 0.1) ** 0.25
    rho = el.RHO_CU_20C * (1 + el.ALPHA_CU * (ta + rise - 20))
    g = 2 * h * w_mm / 1000 + 2 * math.sqrt(2 * h * 0.3 * board / 1000)
    return math.sqrt(rise * g * (w_mm / 1000) * (t_mm / 1000) / rho)


@pytest.mark.parametrize("rise, w, t, ta, board", [(20.0, 2.0, 0.035, 20.0, 1.6), (1.0, 13.0, 0.0348, 25.0, 1.6), (60.0, 0.4, 0.07, 65.0, 0.8), (5.0, 0.2, 0.035, 40.0, 1.0)])
def test_current_rise_and_width_belong_together(rise, w, t, ta, board):
    i = el.bare_board_current_a(rise, w, t, ta, board)
    assert i == pytest.approx(_by_hand(rise, w, t, ta, board), rel=1e-12)
    assert el.bare_board_rise_c(i, w, t, ta, board) == pytest.approx(rise, rel=1e-6)
    assert el.bare_board_width_mm(i, rise, t, ta, board) == pytest.approx(w, rel=1e-9)


def test_the_film_and_the_defaults():
    assert el._board_film(20.0, 20.0) == pytest.approx(10.0, abs=0.5)              # Adam's 10 W/m2K at a 20 C rise
    assert el.bare_board_current_a(20.0, 2.0, 0.035) == pytest.approx(4.0, rel=0.05)  # Adam's scenario 1
    assert el.bare_board_current_a(20.0, 10.0, 0.035) == pytest.approx(12.6, rel=0.05)
    i = el.bare_board_current_a(20.0, 2.0, 0.035)
    assert el.bare_board_rise_c(i, 2.0, 0.035) == pytest.approx(20.0) and el.bare_board_width_mm(i, 20.0, 0.035) == pytest.approx(2.0)
    assert [el.bare_board_current_a(*x) for x in ((0.0, 1.0, 0.035), (20.0, 0.0, 0.035), (20.0, 1.0, 0.0))] == [0.0] * 3
    assert el.bare_board_rise_c(0.0, 1.0, 0.035) == 0.0 == el.bare_board_rise_c(0.0, 0.0, 0.035) == el.bare_board_width_mm(-1.0, 20.0, 0.035)
    assert el.bare_board_rise_c(500.0, 1.0, 0.035) == pytest.approx(1063.0)        # it melts first
    assert el.bare_board_rise_c(1.0, 0.0, 0.035) == pytest.approx(1063.0)          # no copper at all


def test_the_limit_with_and_without_a_plane():
    ipc = pd.trace_ampacity_a(5.0, 20.0, 1.0, plane=True)
    bare = pd.trace_ampacity_a(5.0, 20.0, 1.0)
    t = el.OZ_TO_UM / 1000
    assert bare == pytest.approx(el.bare_board_current_a(20.0, 5.0, t)) and bare < 0.85 * ipc
    assert pd.trace_ampacity_a(0.25, 20.0, 1.0) == pd.trace_ampacity_a(0.25, 20.0, 1.0, plane=True)      # a narrow trace: IPC-2221
    assert pd.required_width_mm(bare, 20.0, 1.0) == pytest.approx(5.0) and pd.required_width_mm(ipc, 20.0, 1.0, plane=True) == pytest.approx(5.0)
    assert pd.required_width_mm(10.0, 20.0, 1.0, ambient_c=65.0) == pytest.approx(el.bare_board_width_mm(10.0, 20.0, t, 65.0))
    assert pd.required_width_mm(5.0, 20.0, 0.0) == math.inf and pd.required_width_mm(5.0, 0.0, 1.0) == 0.0
    rows = [pd.prescribe_trace(10.0, plane=p)["rows"][2]["width_mm"] for p in (True, False)]
    assert rows == pytest.approx([pd.required_width_mm(10.0, 20.0, 1.0, plane=p) for p in (True, False)]) and rows[1] > 1.4 * rows[0]


def _board(pour=None, layer="B.Cu", width=18.0, amps=20.0):
    zone = "" if pour is None else (f'(zone (net 2) (net_name "GND") (layer "{layer}") (filled_polygon (layer "{layer}") (pts '
                                    + " ".join(f"(xy {x} {y})" for x, y in pour) + ")))")
    b = pd.parse_kicad_pcb(
        '(kicad_pcb (version 20221018) (layers (0 "F.Cu" signal) (31 "B.Cu" signal)) (net 0 "") (net 1 "PWR") (net 2 "GND") '
        f'(segment (start 10 20) (end 50 20) (width {width}) (layer "F.Cu") (net 1)) {zone})')
    a = pd.auto_assign_net_currents(b, ledger=None)
    pd.declare_net_current(a, 1, amps, voltage_v=12.0)
    return b, a


def _heat(b, a):
    return [f for f in pd.diagnose(b, a).findings if f.check in ("trace ampacity — PWR", "IPC-2152 worst case — PWR")]


SQUARE = [(0, 0), (60, 0), (60, 40), (0, 40)]


def test_a_plane_is_found_only_where_there_is_one():
    seg = _board()[0].segments[0]
    assert pd.plane_under(_board(SQUARE)[0], seg) is True
    assert pd.plane_under(_board()[0], seg) is False
    assert pd.plane_under(_board(SQUARE, layer="F.Cu")[0], seg) is False                      # on the trace's own layer
    assert pd.plane_under(_board([(0, 15), (60, 15), (60, 25), (0, 25)])[0], seg) is False    # under it, but only 600 mm2
    assert pd.plane_under(_board([(0, 0), (40, 0), (40, 40), (0, 40)])[0], seg) is False      # it stops before the end
    assert pd.plane_under(_board([(20, 0), (80, 0), (80, 40), (20, 40)])[0], seg) is False    # it begins after the start
    notch = [(0, 0), (25, 0), (25, 30), (35, 30), (35, 0), (60, 0), (60, 40), (0, 40)]        # a slot across the middle
    assert pd.plane_under(_board(notch)[0], seg) is False


def test_the_doctor_uses_the_bare_board_where_no_plane_lies():
    """18 mm at 20 A: within IPC-2221's 20 C rise and twice the melting current, but not on a board without a plane. Under
    about 10 A the melting rule asks for more than either."""
    assert _heat(*_board(SQUARE)) == []                                                       # and no IPC-2152 note: there is a plane
    (f,) = _heat(*_board())
    assert f.check == "trace ampacity — PWR" and f.severity in (Severity.WARN, Severity.FAIL)
    assert "(heating on a board without a copper plane under this net + Onderdonk fusing" in f.message
    assert f.detail["required_width_mm"] > 18.0
    narrow = _heat(*_board(SQUARE, width=0.5, amps=8.0))
    assert "(IPC-2221 heating + Onderdonk fusing" in narrow[0].message
