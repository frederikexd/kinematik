# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""Batch 5, second half: heat, the active anti-roll bar's circuit, suspension geometry, a wing near the ground and a hole
near an edge. Run by three_tools_batch5.py, which says what to install."""
from __future__ import annotations

import json
import math
import re
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "scripts")]
from three_tools_benchmark import _cli, _octave                                             # noqa: E402

BENCH = ROOT / "benchmarks" / "three_tools"
REG = json.loads((BENCH / "limits_batch5.json").read_text())["checks"]
PATHS: dict = {}


def _m(values) -> str:
    return "[" + " ".join(f"{float(v):.12g}" for v in values) + "]"


def _pwl(t, y) -> str:
    """A piecewise-linear source for ngspice, broken into lines."""
    pairs = [f"{a:.9g} {b:.9g}" for a, b in zip(t, y)]
    return "\n".join("+ " + " ".join(pairs[k:k + 8]) for k in range(0, len(pairs), 8))


def _table(text: str) -> np.ndarray:
    """The numbers ngspice's `wrdata` wrote: time and value, in pairs of columns."""
    return np.array([[float(v) for v in line.split()] for line in text.strip().splitlines()])


def _cvodes(rhs, x0, times, np_params=0):
    """Integrate dx/dt = rhs(t, x) with SUNDIALS through CasADi; the states at `times` (times[0] is the start)."""
    import casadi as ca
    x, t = ca.MX.sym("x", len(x0)), ca.MX.sym("t")
    f = ca.integrator("f", "cvodes", {"x": x, "t": t, "ode": rhs(t, x)}, float(times[0]), [float(v) for v in times[1:]],
                      {"reltol": 1e-9, "abstol": 1e-9, "max_num_steps": 200000})
    return np.column_stack([np.array(x0, float), np.array(f(x0=x0)["xf"])])


# ---- wax around a cell -----------------------------------------------------------------------------------------------
def _cell_case(c: dict) -> list:
    """(current A, cooling W/K, wax g, cell) of a single cell; its resistance falls with temperature as in the cell record."""
    from suspension.pack_thermal import CellParams
    cell = CellParams()
    return [(i, h * cell.surface_area_m2, g, cell) for i, h, g in c["cases_current_h_wax_g"]]


def pcm_buffer(c: dict) -> list:
    """Seconds from the start of melting to the last solid wax."""
    from suspension import pack_thermal as pt, pcm_cooling as pcm
    out, t = [], np.arange(0.0, 1500.0, 0.5)
    for i, h, g in c["cases_current_h_wax_g"]:
        lay = pt.PackLayout(rows=1, cols=1, series=1, parallel=1)
        run = pt.PackThermalModel(lay, airflow=pt.AirflowParams(h_floor=h)).simulate(t, np.full(t.size, i))
        r = pcm.evaluate_pcm_buffer(run, lay, pcm.PCMAllocation(pcm.default_pcm(), g))
        out.append(float(r.hold_time_s) if r.hold_time_s is not None else 0.0)
    return out


def _r_cell(cell) -> str:
    return f"({cell.r_internal_ohm}*(1+({cell.r_tempco_per_c})*({{T}}-25)))"


def _wax_ngspice(i, ga, g, cell) -> float:
    """Temperature is a voltage; the wax's latent heat widens the capacitor between 43 and 47 C."""
    r = _r_cell(cell).replace("{T}", "V(T)")
    cap = f"({cell.mass_kg * cell.cp}+{g}*(V(T)<43 ? 2.0 : (V(T)>47 ? 2.2 : {200.0 / 4 + 2.1})))"
    net = f"""wax
C1 T 0 1 IC=30
B1 0 T I = ({i * i}*{r} - {ga}*(V(T)-30))/{cap}
.tran 0.02 700 0 0.02 uic
.control
run
meas tran a when v(T)=43 rise=1
meas tran b when v(T)=47 rise=1
print a b
.endc
.end
"""
    a, b = (float(re.search(rf"^{k}\s+=\s+(\S+)", _cli(["ngspice", "-b", "n.cir"], {"n.cir": net}), re.M).group(1)) for k in "ab")
    return b - a


def _wax_octave(i, ga, g, cell) -> float:
    """Enthalpy method: the state is the heat stored, the temperature follows from it."""
    c0, r = cell.mass_kg * cell.cp, _r_cell(cell).replace("{T}", "T")
    code = f"""C={c0};g={g}; h1=(C+2*g)*13; h2=h1+4*C+g*(200+2.1*4);
function T=temp(H,C,g,h1,h2) if H<h1, T=30+H/(C+2*g); elseif H<h2, T=43+4*(H-h1)/(h2-h1); else T=47+(H-h2)/(C+2.2*g); end; end
function q=heat(T) q={i * i}*{r}-{ga}*(T-30); end
f=@(t,H) heat(temp(H,C,g,h1,h2));
o=odeset('RelTol',1e-8,'MaxStep',0.5,'Events',@(t,H) deal([H-h1;H-h2],[0;1],[1;1]));
[t,H,te]=ode45(f,[0 1500],0,o); printf('%.10g ', te(end)-te(1));"""
    return _octave(code)[-1]


def _wax_casadi(i, ga, g, cell) -> float:
    import casadi as ca
    c0 = cell.mass_kg * cell.cp
    h1 = (c0 + 2 * g) * 13
    h2 = h1 + 4 * c0 + g * (200 + 2.1 * 4)

    def rhs(t, h):
        temp = ca.if_else(h < h1, 30 + h / (c0 + 2 * g), ca.if_else(h < h2, 43 + 4 * (h - h1) / (h2 - h1), 47 + (h - h2) / (c0 + 2.2 * g)))
        return i * i * cell.r_internal_ohm * (1 + cell.r_tempco_per_c * (temp - 25)) - ga * (temp - 30)
    t = np.linspace(0, 1500, 6001)
    h = _cvodes(rhs, [0.0], t)[0]
    return float(np.interp(h2, h, t) - np.interp(h1, h, t))


def pcm_buffer_refs(c: dict) -> dict:
    return {name: [f(*x) for x in _cell_case(c)] for name, f in (("ngspice", _wax_ngspice), ("Octave", _wax_octave), ("CasADi and SUNDIALS", _wax_casadi))}


# ---- tire layers -----------------------------------------------------------------------------------------------------
READ_AT = (5.0, 12.0, 20.0)


def _tire_run() -> SimpleNamespace:
    """20 s of driving at 200 Hz, the four tires loaded differently, one of them lifting now and then."""
    t = np.linspace(0, 20, 4001)
    w = np.array([1.0, 1.6, 0.8, 1.9])
    fz = 700 * w * (1 + 0.5 * np.sin(1.3 * t))[:, None]
    fz[:, 2] = np.maximum(560 * (1 + 1.4 * np.sin(1.3 * t)), 0.0)
    alpha = np.radians(4 + 3 * np.sin(1.1 * t))[:, None] * np.array([1.0, 1.1, 0.8, 0.9])
    return SimpleNamespace(ok=True, t=t, Fz=fz, Fy=1.4 * fz * np.sin(1.5 * np.arctan(10 * alpha)), Fx=0.4 * fz * np.cos(0.9 * t)[:, None], alpha=alpha,
                           u=16 + 6 * np.sin(0.7 * t), meta={})


def thermic_patch(c: dict) -> list:
    """Surface, core and carcass temperature of the four tires after 5, 12 and 20 s."""
    from suspension.thermic_patch import run_thermic_patch
    run = _tire_run()
    r = run_thermic_patch(run)
    return [float(np.interp(at, run.t, x[:, k])) for k in range(4) for x in (r.T_surface, r.T_core, r.T_carcass) for at in READ_AT]


def _tire_inputs(k: int) -> tuple:
    """Heat (W) into surface and carcass and the surface's cooling (W/K) against time for tire k, from the parameters' own
    definitions; and the constants (three heat capacities, three conductances, road conductance)."""
    from suspension.thermic_patch import default_ladder_params
    from suspension.tire_thermal import default_thermal_params
    p, q, d = default_thermal_params(), default_ladder_params(), _tire_run()
    slide = np.hypot(d.Fy[:, k], 0.35 * d.Fx[:, k]) * d.u * np.abs(np.sin(d.alpha[:, k]))
    cap = (p.m_tread_kg * q.surface_mass_frac * p.cp_tread, p.m_tread_kg * (1 - q.surface_mass_frac) * p.cp_tread, p.m_carcass_kg * p.cp_carcass)
    road = np.where(d.Fz[:, k] > 1.0, p.k_track * q.surface_to_road_frac, 0.0)
    return (d.t, p.fric_to_tread * slide, p.roll_resist_coeff * d.Fz[:, k] * d.u, (p.h_air0 + p.h_air1 * d.u) * p.area_tread_m2 * q.surface_mass_frac, road,
            cap, (q.k_surface_core, q.k_core_carcass, q.k_carcass_gas), q.track_temp_c)


def _layers_ngspice(k: int) -> list:
    t, qs, qc, air, road, cap, g, t_road = _tire_inputs(k)
    net = "tire\n" + "".join(f"V{n} {n} 0 PWL(\n{_pwl(t, y)}\n+ )\n" for n, y in (("qs", qs), ("qc", qc), ("ga", air), ("gr", road))) + f"""
C1 s 0 {cap[0]} IC=55
C2 c 0 {cap[1]} IC=55
C3 k 0 {cap[2]} IC=55
R1 s c {1 / g[0]}
R2 c k {1 / g[1]}
R3 k gas {1 / g[2]}
Vgas gas 0 55
B1 0 s I = V(qs) - V(ga)*(V(s)-30) - V(gr)*(V(s)-{t_road})
B2 0 k I = V(qc)
.tran 5m 20 0 5m uic
.control
run
wrdata out.data v(s) v(c) v(k)
.endc
.end
"""
    d = _table(_cli(["ngspice", "-b", "n.cir"], {"n.cir": net}, "out.data"))
    return [float(np.interp(at, d[:, 0], d[:, j])) for j in (1, 3, 5) for at in READ_AT]


def _layers_octave(k: int) -> list:
    t, qs, qc, air, road, cap, g, t_road = _tire_inputs(k)
    code = f"""U=[{_m(qs)};{_m(qc)};{_m(air)};{_m(road)}]; t={_m(t)};
function d=f(tt,x,t,U) j=min(floor(tt/(t(2)-t(1)))+1,length(t)-1); w=(tt-t(j))/(t(2)-t(1)); u=(1-w)*U(:,j)+w*U(:,j+1);
 d=[(u(1)-u(3)*(x(1)-30)-u(4)*(x(1)-{t_road})-{g[0]}*(x(1)-x(2)))/{cap[0]}; ({g[0]}*(x(1)-x(2))-{g[1]}*(x(2)-x(3)))/{cap[1]};
    ({g[1]}*(x(2)-x(3))+u(2)-{g[2]}*(x(3)-55))/{cap[2]}]; end
[tt,X]=ode45(@(a,b) f(a,b,t,U),[0 {' '.join(map(str, READ_AT))}],[55;55;55],odeset('RelTol',1e-7,'MaxStep',0.02)); printf('%.10g ', X(2:4,:));"""
    return _octave(code)


def _layers_casadi(k: int) -> list:
    import casadi as ca
    t, qs, qc, air, road, cap, g, t_road = _tire_inputs(k)
    fs = [ca.interpolant(n, "linear", [t], y) for n, y in (("a", qs), ("b", qc), ("c", air), ("d", road))]

    def rhs(tt, x):
        a, b, h, r = (f(tt) for f in fs)
        return ca.vertcat((a - h * (x[0] - 30) - r * (x[0] - t_road) - g[0] * (x[0] - x[1])) / cap[0], (g[0] * (x[0] - x[1]) - g[1] * (x[1] - x[2])) / cap[1],
                          (g[1] * (x[1] - x[2]) + b - g[2] * (x[2] - 55)) / cap[2])
    return [float(v) for v in _cvodes(rhs, [55.0] * 3, (0.0, *READ_AT))[:, 1:].ravel()]


def thermic_patch_refs(c: dict) -> dict:
    return {name: [v for k in range(4) for v in f(k)] for name, f in (("ngspice", _layers_ngspice), ("Octave", _layers_octave), ("CasADi and SUNDIALS", _layers_casadi))}


# ---- the active anti-roll bar's circuit ------------------------------------------------------------------------------
_FORGE: list = []


def _forge_runs() -> list:
    """The step steer with healthy electrics, and with the defect that pulls the bus lowest without a reboot."""
    if not _FORGE:
        from suspension import simulforge as sf
        from suspension.dynamics import VehicleDynamics, VehicleParams
        runs = {k: sf.run_simulforge(VehicleDynamics(VehicleParams()), "step_steer", k) for k in sf.degradation_presets()}
        calm = {k: r for k, r in runs.items() if r.ok and r.elec.n_brownouts == 0 and k != "nominal"}
        _FORGE.extend([runs["nominal"], min(calm.values(), key=lambda r: r.elec.V_bus.min())])
    return _FORGE


def simulforge(c: dict) -> list:
    """Per run: lowest bus voltage, highest bus current, energy (Wh), highest moment of the front actuator (Nm)."""
    return [float(v) for r in _forge_runs() for v in (r.elec.V_bus[1:].min(), r.elec.I_bus.max(), r.elec.E_Wh[-1], np.abs(r.elec.M_act[:, 0]).max())]


def _forge_inputs(r) -> tuple:
    from scipy.interpolate import CubicSpline
    t, phi = r.mech.t, r.mech.roll
    a, b = r.actuator, r.bus
    return t, phi, CubicSpline(t, phi).derivative()(t), a, b, a.Kt * a.gear * a.eff, b.R_int_ohm + b.R_harness_ohm, 2 * a.i_quiescent_A + b.I_other_A


def _forge_ngspice(r) -> list:
    """One winding stands for both, as front and rear are asked for the same; its current counts twice on the bus."""
    t, phi, dphi, a, b, k, rs, i0 = _forge_inputs(r)
    net = f"""forge
Vp p 0 PWL(
{_pwl(t, phi)}
+ )
Vd d 0 PWL(
{_pwl(t, dphi)}
+ )
Bm m 0 V = max(min(-({a.kp}*V(p)+{a.kd}*V(d))/2, {a.M_max_Nm}), -{a.M_max_Nm})
Bv v 0 V = max(min({a.R_ohm / k}*V(m)+{a.Ke * a.gear}*V(d), {a.duty_max}*V(bus)), -{a.duty_max}*V(bus))
Be e 0 V = {a.Ke * a.gear}*V(d)
R1 v w {a.R_ohm}
L1 w e {a.L_H} IC=0
Bi bi 0 V = 2*abs(i(L1))+{i0}
Bb buso 0 V = {b.V_oc}-{rs}*V(bi)
Rb buso bus 1m
Cb bus 0 1u IC={b.V_oc - rs * i0}
.tran 0.2m {t[-1]:.9g} 0 0.2m uic
.control
run
wrdata out.data v(bus) v(bi) i(L1)
.endc
.end
"""
    x = _table(_cli(["ngspice", "-b", "n.cir"], {"n.cir": net}, "out.data"))
    x = x[x[:, 0] > 1e-3]
    e = float(np.sum(np.diff(x[:, 0]) * (x[1:, 1] * x[1:, 3] + x[:-1, 1] * x[:-1, 3]) / 2) / 3600)
    return [float(x[:, 1].min()), float(x[:, 3].max()), e, float(np.abs(x[:, 5]).max() * k)]


def _forge_rhs(a, b, k, rs, i0, lib):
    """The equations, for a library with min, max and abs: winding current and energy against roll and roll rate."""
    def f(i, phi, dphi):
        moment = lib.max(lib.min(-(a.kp * phi + a.kd * dphi) / 2, a.M_max_Nm), -a.M_max_Nm)
        back, bus_i = a.Ke * a.gear * dphi, 2 * lib.abs(i) + i0
        bus = b.V_oc - rs * bus_i
        volts = lib.max(lib.min(a.R_ohm * moment / k + back, a.duty_max * bus), -a.duty_max * bus)
        return (volts - a.R_ohm * i - back) / a.L_H, bus * bus_i / 3600.0, bus, bus_i
    return f


def _forge_casadi(r) -> list:
    import casadi as ca
    t, phi, dphi, a, b, k, rs, i0 = _forge_inputs(r)
    fp, fd = (ca.interpolant(n, "linear", [t], y) for n, y in (("p", phi), ("d", dphi)))
    f = _forge_rhs(a, b, k, rs, i0, SimpleNamespace(max=ca.fmax, min=ca.fmin, abs=ca.fabs))
    x = _cvodes(lambda s, y: ca.vertcat(*f(y[0], fp(s), fd(s))[:2]), [0.0, 0.0], t)
    bus_i = 2 * np.abs(x[0]) + i0
    return [float((b.V_oc - rs * bus_i).min()), float(bus_i.max()), float(x[1, -1]), float(np.abs(x[0]).max() * k)]


def _forge_octave(r) -> list:
    t, phi, dphi, a, b, k, rs, i0 = _forge_inputs(r)
    code = f"""t={_m(t)}; P={_m(phi)}; D={_m(dphi)};
function y=g(s,x,t,P,D) p=interp1(t,P,s); d=interp1(t,D,s); M=max(min(-({a.kp}*p+{a.kd}*d)/2,{a.M_max_Nm}),-{a.M_max_Nm}); e={a.Ke * a.gear}*d;
 I=2*abs(x(1))+{i0}; V={b.V_oc}-{rs}*I; v=max(min({a.R_ohm / k}*M+e,{a.duty_max}*V),-{a.duty_max}*V); y=[(v-{a.R_ohm}*x(1)-e)/{a.L_H}; V*I/3600]; end
[s,X]=ode45(@(s,x) g(s,x,t,P,D),[0 t(end)],[0;0],odeset('RelTol',1e-6,'AbsTol',1e-7,'MaxStep',2e-3)); I=2*abs(X(:,1))+{i0};
printf('%.10g ', min({b.V_oc}-{rs}*I), max(I), X(end,2), max(abs(X(:,1)))*{k});"""
    return _octave(code)


def simulforge_refs(c: dict) -> dict:
    return {name: [v for r in _forge_runs() for v in f(r)] for name, f in (("ngspice", _forge_ngspice), ("Octave", _forge_octave), ("CasADi and SUNDIALS", _forge_casadi))}


# ---- suspension geometry in other solvers ----------------------------------------------------------------------------
LEGS = (("upper_outer", "upper_front_inner"), ("upper_outer", "upper_rear_inner"), ("lower_outer", "lower_front_inner"),
        ("lower_outer", "lower_rear_inner"), ("tie_rod_outer", "tie_rod_inner"))


def _points(hp) -> dict:
    keys = {n for pair in LEGS for n in pair} | {"contact_patch"}
    return {**{n: np.array(getattr(hp, n), float) for n in keys}, "static_camber": getattr(hp, "static_camber", 0.0), "static_toe": getattr(hp, "static_toe", 0.0)}


class _Upright:
    """Reads camber, toe, scrub, caster and roll-center height off a pose `x -> R x + p` of the upright; the definitions of
    KinematiK's documentation, written out again."""

    def __init__(self, hp: dict):
        self.hp = hp
        cam, toe = np.radians(hp["static_camber"]), np.radians(hp["static_toe"])
        s = np.array([np.sin(toe), np.cos(toe) * np.cos(cam), -np.sin(cam)])
        self.spin = s / np.linalg.norm(s)
        self.legs = [(hp[a], hp[b], float(np.linalg.norm(hp[a] - hp[b]))) for a, b in LEGS]
        self.setup()

    def setup(self):
        """Whatever the solver needs once per geometry."""

    def pose(self, travel: float) -> tuple:
        raise NotImplementedError

    def read(self, travel: float) -> dict:
        rot, p = self.pose(travel)
        s = rot @ self.spin
        uo, lo, cp = (rot @ self.hp[n] + p for n in ("upper_outer", "lower_outer", "contact_patch"))
        k = (uo - lo) / np.linalg.norm(uo - lo)
        ground = lo + (cp[2] - lo[2]) / k[2] * k
        return {"camber": math.degrees(-math.atan2(s[2], abs(s[1]))), "toe": math.degrees(math.atan2(s[0], abs(s[1]))),
                "scrub": cp[1] - ground[1], "caster": math.degrees(math.atan2(k[0], k[2])), "uo": uo, "lo": lo, "cp": cp}

    def roll_center(self, d: dict) -> float:
        """Each ball joint moves across its arm's axis; the front-view normals meet in the instant center."""
        lines = []
        for joint, a, b in ((d["uo"], "upper_front_inner", "upper_rear_inner"), (d["lo"], "lower_front_inner", "lower_rear_inner")):
            v = np.cross(self.hp[b] - self.hp[a], joint - self.hp[a])
            lines.append((v[1], v[2], v[1] * joint[1] + v[2] * joint[2]))                 # v . (y, z) = v . joint
        y, z = np.linalg.solve([lines[0][:2], lines[1][:2]], [lines[0][2], lines[1][2]])
        cp = d["cp"]
        return float(cp[2] - cp[1] * (z - cp[2]) / (y - cp[1]))

    def metrics(self) -> np.ndarray:
        """Camber at 25 mm bump, toe change over +-25 mm, roll-center height, scrub radius and caster at ride height."""
        up, down, mid = self.read(25.0), self.read(-25.0), self.read(0.0)
        return np.array([up["camber"], up["toe"] - down["toe"], self.roll_center(mid), mid["scrub"], mid["caster"]])


class _Pinocchio(_Upright):
    """The upright as a free body; Newton steps on the leg lengths with Pinocchio's own Jacobians."""

    def setup(self):
        import pinocchio as pin
        self.pin = pin
        self.model = pin.Model()
        j = self.model.addJoint(0, pin.JointModelFreeFlyer(), pin.SE3.Identity(), "u")
        self.model.appendBodyToJoint(j, pin.Inertia.Random(), pin.SE3.Identity())
        self.frames = [self.model.addFrame(pin.Frame(f"p{k}", j, 0, pin.SE3(np.eye(3), a), pin.FrameType.OP_FRAME)) for k, (a, _, _) in enumerate(self.legs)]
        self.data = self.model.createData()

    def pose(self, travel):
        pin, q = self.pin, self.pin.neutral(self.model)
        for _ in range(30):
            pin.computeJointJacobians(self.model, self.data, q); pin.updateFramePlacements(self.model, self.data)
            rows, res = [], []
            for f, (_, b, length) in zip(self.frames, self.legs):
                d = self.data.oMf[f].translation - b
                jac = pin.getFrameJacobian(self.model, self.data, f, pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)[:3]
                rows.append(d @ jac / np.linalg.norm(d)); res.append(np.linalg.norm(d) - length)
                if len(rows) == 3:                                                        # the third leg ends at the lower ball joint
                    low = jac[2], self.data.oMf[f].translation[2] - self.hp["lower_outer"][2] - travel
            rows.append(low[0]); res.append(low[1])
            q = pin.integrate(self.model, q, -np.linalg.solve(np.array(rows), np.array(res)))
            if max(map(abs, res)) < 1e-10:
                break
        pin.forwardKinematics(self.model, self.data, q)
        m = self.data.oMi[1]
        return m.rotation.copy(), m.translation.copy()


class _CasADi(_Upright):
    """A quaternion and a translation, solved by CasADi's root finder with exact derivatives."""
    solver = None

    def setup(self):
        import casadi as ca
        if _CasADi.solver is None:
            x, p = ca.SX.sym("x", 7), ca.SX.sym("p", 36)
            w, a, b, c = x[0], x[1], x[2], x[3]
            rot = ca.vertcat(ca.horzcat(1 - 2 * (b * b + c * c), 2 * (a * b - w * c), 2 * (a * c + w * b)),
                             ca.horzcat(2 * (a * b + w * c), 1 - 2 * (a * a + c * c), 2 * (b * c - w * a)),
                             ca.horzcat(2 * (a * c - w * b), 2 * (b * c + w * a), 1 - 2 * (a * a + b * b)))
            move = (lambda v: rot @ v + x[4:7] * 100)
            res = [ca.sumsqr(x[:4]) - 1]
            for k in range(5):
                res.append((ca.sumsqr(move(p[7 * k:7 * k + 3]) - p[7 * k + 3:7 * k + 6]) - p[7 * k + 6] ** 2) / 1e5)
            res.append((move(p[14:17])[2] - p[35]) / 100)
            _CasADi.solver = ca.rootfinder("r", "newton", {"x": x, "p": p, "g": ca.vertcat(*res)}, {"abstol": 1e-13})
            _CasADi.rot = ca.Function("rot", [x], [rot])
        self.p = np.concatenate([np.concatenate([a, b, [length]]) for a, b, length in self.legs])

    def pose(self, travel):
        x = np.array(_CasADi.solver(x0=[1, 0, 0, 0, 0, 0, 0], p=np.append(self.p, self.hp["lower_outer"][2] + travel))["x"]).ravel()
        return np.array(_CasADi.rot(x)), x[4:7] * 100


class _SciPy(_Upright):
    """scripts/independent_kinematics.py: a rotation vector and a translation, solved with fsolve."""

    def setup(self):
        from independent_kinematics import Corner
        self.corner = Corner(self.hp)

    def pose(self, travel):
        from scipy.spatial.transform import Rotation
        x = self.corner.solve(travel)
        rot = Rotation.from_rotvec(x[:3]).as_matrix()
        return rot, self.corner.lo0 + x[3:] - rot @ self.corner.lo0


class _MuJoCo(_Upright):
    """Two arms on hinges, a tie rod on a ball joint and a free upright, pinned together; let go until it rests."""

    def pose(self, travel):
        import mujoco
        hp = {k: np.asarray(v, float) / 1000 for k, v in self.hp.items()}
        s = (lambda v: " ".join(f"{x:.12g}" for x in v))
        lo, a, b = hp["lower_outer"], hp["lower_front_inner"], hp["lower_rear_inner"]
        axis = (b - a) / np.linalg.norm(b - a)
        r = lo - a - (lo - a) @ axis * axis                                               # the arm's angle for this height
        need, side = travel / 1000, np.cross(axis, r)
        amp, off = math.hypot(r[2], side[2]), math.atan2(side[2], r[2])
        angle = min((x + off + 2 * math.pi * n for x in (math.acos((r[2] + need) / amp), -math.acos((r[2] + need) / amp)) for n in (-1, 0, 1)), key=abs)
        arm = (lambda n, at, ax: f'<body name="{n}"><joint name="{n}" type="hinge" pos="{s(at)}" axis="{s(ax)}" damping="0.02"/>'
               f'<inertial pos="{s(at)}" mass="0.1" diaginertia="1e-3 1e-3 1e-3"/></body>')
        up_a, up_b = hp["upper_front_inner"], hp["upper_rear_inner"]
        pin = (lambda n, at: f'<connect body1="u" body2="{n}" anchor="{s(at)}" solref="0.004 1" solimp="0.999 0.9999 1e-6"/>')
        model = mujoco.MjModel.from_xml_string(
            f'<mujoco><option gravity="0 0 0" timestep="0.001" iterations="200" tolerance="1e-14" integrator="implicitfast"/><worldbody>{arm("L", a, b - a)}'
            f'{arm("U", up_a, up_b - up_a)}<body name="T"><joint type="ball" pos="{s(hp["tie_rod_inner"])}" damping="0.02"/><inertial pos="{s(hp["tie_rod_inner"])}" '
            f'mass="0.1" diaginertia="1e-3 1e-3 1e-3"/></body><body name="u"><joint name="u" type="free" damping="0.5"/><inertial pos="{s(lo)}" mass="0.1" '
            f'diaginertia="1e-3 1e-3 1e-3"/></body></worldbody><equality>{pin("L", lo)}{pin("U", hp["upper_outer"])}{pin("T", hp["tie_rod_outer"])}'
            f'<joint joint1="L" polycoef="{angle:.12g} 0 0 0 0" solref="0.02 1" solimp="0.999 0.9999 1e-6"/></equality></mujoco>')
        data = mujoco.MjData(model)
        for _ in range(4000):
            mujoco.mj_step(model, data)
        k = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "u")
        return data.xmat[k].reshape(3, 3).copy(), data.xpos[k] * 1000


# ---- tolerances ------------------------------------------------------------------------------------------------------
def _shop(c: dict, name: str):
    from suspension import kinematik_stochastic as ks
    return ks.ToleranceField.preset(name)


def stochastic(c: dict) -> list:
    """Per shop: the share of corners inside every band, and per metric the spread from 5 to 95 % as a share of its band."""
    from suspension import kinematik_stochastic as ks
    from suspension.kinematics import Hardpoints
    out = []
    for name in c["shop"]:
        r = ks.stochastic_sweep(Hardpoints.default(), _shop(c, name), n=20000, seed=1)
        out += [float(r.yield_frac)] + [float(v) for v in (r.p95 - r.p05) / r.bands]
    return out


def _by_openturns(lo, hi, n):
    import openturns as ot
    ot.RandomGenerator.SetSeed(7)
    return np.array(ot.JointDistribution([ot.Uniform(float(a), float(b)) for a, b in zip(lo, hi)]).getSample(n))


def _by_chaospy(lo, hi, n):
    import chaospy
    np.random.seed(7)
    return chaospy.J(*[chaospy.Uniform(a, b) for a, b in zip(lo, hi)]).sample(n, rule="latin_hypercube").T


def _by_numpy(lo, hi, n):
    return np.random.default_rng(7).uniform(lo, hi, (n, len(lo)))


def stochastic_refs(c: dict) -> dict:
    """Every sample is a corner solved in full by the other solver; the bands are KinematiK's defaults."""
    from suspension.kinematics import Hardpoints
    from suspension.kinematik_stochastic import YieldSpec
    base, bands, out = _points(Hardpoints.default()), np.array(list(YieldSpec().bands()), float), {}
    for tool, solver, draw in (("Pinocchio and OpenTURNS", _Pinocchio, _by_openturns), ("CasADi and Chaospy", _CasADi, _by_chaospy), ("SciPy and NumPy", _SciPy, _by_numpy)):
        out[tool] = []
        m0 = solver(base).metrics()
        for name in c["shop"]:
            f = _shop(c, name)
            coords = [(p, k) for p in f.specs for k in range(3)]
            lo, hi = (np.array([getattr(f.specs[p], side)[k] for p, k in coords]) for side in ("lo", "hi"))
            d = []
            for x in draw(lo, hi, c["samples"]):
                hp = {n: (v.copy() if isinstance(v, np.ndarray) else v) for n, v in base.items()}
                for (p, k), e in zip(coords, x):
                    if p in hp:
                        hp[p][k] += e
                d.append(solver(hp).metrics() - m0)
            d = np.array(d)
            out[tool] += [float(np.all(np.abs(d) <= bands, axis=1).mean())] + [float(v) for v in (np.percentile(d, 95, 0) - np.percentile(d, 5, 0)) / bands]
    return out


# ---- the inverse solve -----------------------------------------------------------------------------------------------
STATIONS = np.array([-25.0, -12.5, 0.0, 12.5, 25.0])
_FOUND: list = []


def _asked() -> tuple:
    """The drawn curves: camber (deg) from -1.5 at ride height with 0.035 deg/mm of gain, toe flat; and their bands."""
    return -1.5 - 0.035 * STATIONS, np.zeros(5), 0.10, 0.03


def _found():
    if not _FOUND:
        from suspension import inverse_genesis as ig
        from suspension.kinematics import Hardpoints
        cam, toe, bc, bt = _asked()
        hp = Hardpoints.default()
        want = ig.GenesisTargets([ig.TargetCurve("camber_deg", STATIONS, cam, np.full(5, bc)), ig.TargetCurve("toe_deg", STATIONS, toe, np.full(5, bt))])
        room = ig.LegalVolume.around(hp, 25.0, points=["upper_front_inner", "upper_rear_inner", "tie_rod_inner", "tie_rod_outer"])
        res = ig.inverse_genesis(hp, want, room, n_starts=4, seed=3)
        if res.winner_hp is None:
            raise RuntimeError("InverseGenesis found no geometry: " + res.reason)
        _FOUND.append(res.winner_hp)
    return _FOUND[0]


def inverse_genesis(c: dict) -> list:
    """Camber and toe of the geometry it found at five heights, then 1 if every point is inside its band."""
    from suspension.inverse_genesis import curves_of
    got, _ = curves_of(_found(), STATIONS)
    return _with_verdict([float(v) for v in (*got["camber_deg"], *got["toe_deg"])])


def _with_verdict(v: list) -> list:
    cam, toe, bc, bt = _asked()
    return v + [float(np.all(np.abs(np.array(v[:5]) - cam) <= bc) and np.all(np.abs(np.array(v[5:10]) - toe) <= bt))]


def inverse_genesis_refs(c: dict) -> dict:
    hp, out = _points(_found()), {}
    for name, solver in (("Pinocchio", _Pinocchio), ("CasADi", _CasADi), ("MuJoCo", _MuJoCo)):
        r = [solver(hp).read(float(t)) for t in STATIONS]
        out[name] = _with_verdict([float(x["camber"]) for x in r] + [float(x["toe"]) for x in r])
    return out


# ---- a wing near the ground ------------------------------------------------------------------------------------------
CHORD, SPAN, ANGLE = 0.25, 1.0, 4.0


def wing_ground_effect(c: dict) -> list:
    """Lift coefficient of a flat wing, nose up 4 deg, with its leading edge at each height."""
    import tempfile

    import trimesh
    from suspension.aero.backends import Attitude, CaseSpec
    from suspension.aero.vortex_lattice import VortexLatticeModel
    out = []
    with tempfile.TemporaryDirectory() as d:
        path = str(Path(d) / "w.stl")
        trimesh.creation.box(extents=[CHORD, SPAN, 0.001]).export(path)
        for h in c["h_over_c"]:
            spec = CaseSpec(attitude=Attitude(pitch_deg=ANGLE, ride_height_mm=1000 * h * CHORD), geometry_path=path, reference_area_m2=CHORD * SPAN)
            out.append(abs(float(VortexLatticeModel(40, 10).solve(spec).c_lift)))
    return out


def _wing_aerosandbox(h) -> float:
    """The wing and its reflection in the road, as two wings of one airplane; the lift of the real one."""
    import aerosandbox as asb
    flat = asb.Airfoil("naca0001")
    wings = []
    for sign in (1, -1):
        sec = [asb.WingXSec(xyz_le=[0, y, sign * h], chord=CHORD, twist=sign * ANGLE, airfoil=flat) for y in (-SPAN / 2, SPAN / 2)]
        wings.append(asb.Wing(xsecs=sec, symmetric=False))
    vlm = asb.VortexLatticeMethod(asb.Airplane(wings=wings, s_ref=CHORD * SPAN, c_ref=CHORD, b_ref=SPAN), asb.OperatingPoint(velocity=20.0, alpha=0.0),
                                  spanwise_resolution=40, chordwise_resolution=10, spanwise_spacing_function=np.linspace, align_trailing_vortices_with_wind=True)
    vlm.run()
    f = np.array(vlm.forces_geometry)
    q = 0.5 * vlm.op_point.atmosphere.density() * 400.0
    return abs(float(f[:len(f) // 2, 2].sum())) / (q * CHORD * SPAN)


def _wing_ptera(h) -> float:
    import pterasoftware as ps
    planes = []
    for sign in (1, -1):
        sections = [ps.geometry.wing_cross_section.WingCrossSection(
            airfoil=ps.geometry.airfoil.Airfoil(name="naca0001"), num_spanwise_panels=n, chord=CHORD, Lp_Wcsp_Lpp=(0.0, y, 0.0), angles_Wcsp_to_Wcs_ixyz=(0.0, 0.0, 0.0),
            spanwise_spacing="uniform" if n else None) for n, y in ((40, 0.0), (None, SPAN))]
        planes.append(ps.geometry.airplane.Airplane(wings=[ps.geometry.wing.Wing(
            wing_cross_sections=sections, Ler_Gs_Cgs=(0.0, -SPAN / 2, -sign * h), angles_Gs_to_Wn_ixyz=(0.0, sign * ANGLE, 0.0), symmetric=False, mirror_only=False,
            num_chordwise_panels=10, chordwise_spacing="uniform")], s_ref=CHORD * SPAN, c_ref=CHORD, b_ref=SPAN))
    op = ps.operating_point.OperatingPoint(vCg__E=20.0, alpha=0.0, beta=0.0)
    problem = ps.problems.SteadyProblem(airplanes=planes, operating_point=op)
    solver = ps.steady_ring_vortex_lattice_method.SteadyRingVortexLatticeMethodSolver(problem)
    solver.run()
    return abs(float(planes[0].forces_W[2])) / (op.qInf__E * CHORD * SPAN)


def _wing_oas(h) -> float:
    import openmdao.api as om
    from openaerostruct.aerodynamics.aero_groups import AeroPoint
    from openaerostruct.geometry.geometry_group import Geometry
    nx, ny = 11, 41
    mesh = np.zeros((nx, (ny + 1) // 2, 3))
    x, y = np.linspace(0, CHORD, nx), np.linspace(-SPAN / 2, 0, (ny + 1) // 2)
    mesh[:, :, 0], mesh[:, :, 1] = x[:, None], y[None, :]
    surf = {"name": "wing", "symmetry": True, "S_ref_type": "projected", "type": "aero", "mesh": mesh, "CL0": 0.0, "CD0": 0.0, "k_lam": 0.05,
            "t_over_c_cp": np.array([0.01]), "c_max_t": 0.3, "with_viscous": False, "with_wave": False, "groundplane": h < 100}
    prob = om.Problem(reports=False)
    ivc = om.IndepVarComp()
    for n, v, u in (("v", 20.0, "m/s"), ("alpha", ANGLE, "deg"), ("beta", 0.0, "deg"), ("Mach_number", 0.0, None), ("re", 1e6, "1/m"), ("rho", 1.225, "kg/m**3"),
                    ("cg", np.zeros(3), "m"), ("height_agl", h, "m")):
        ivc.add_output(n, val=v, units=u)
    prob.model.add_subsystem("p", ivc, promotes=["*"])
    prob.model.add_subsystem("wing", Geometry(surface=surf))
    names = ["v", "alpha", "beta", "Mach_number", "re", "rho", "cg"] + (["height_agl"] if surf["groundplane"] else [])
    prob.model.add_subsystem("aero", AeroPoint(surfaces=[surf]), promotes_inputs=names)
    prob.model.connect("wing.mesh", "aero.wing.def_mesh"); prob.model.connect("wing.mesh", "aero.aero_states.wing_def_mesh")
    prob.model.connect("wing.t_over_c", "aero.wing_perf.t_over_c")
    prob.setup(); prob.run_model()
    return abs(float(np.ravel(prob["aero.wing_perf.CL"])[0]))


def wing_ground_effect_refs(c: dict) -> dict:
    h = [x * CHORD for x in c["h_over_c"]]
    return {"AeroSandbox": [_wing_aerosandbox(x) for x in h], "PteraSoftware": [_wing_ptera(x) for x in h], "OpenAeroStruct": [_wing_oas(x) for x in h]}


# ---- a hole near an edge ---------------------------------------------------------------------------------------------
def bearing_tearout(c: dict) -> list:
    """The load (N) at which the hole reaches yield: the lower of bearing and tear-out."""
    from suspension import bracket_fos as bf
    out = []
    for w, t, d, e in c["cases_width_thickness_hole_edge"]:
        b = bf.Bracket("b", "Steel 1018 CR (cold-rolled)", w, t, 1000.0, hole_dia_mm=d, edge_dist_mm=e, load_is_shear=False)
        out.append(1000.0 * min(m.fos for m in bf.screen_bracket(b).modes if "bearing" in m.mode or "tear-out" in m.mode))
    return out


def _collapse_calculix(w, t, d, e, sy=370.0) -> float:
    """A plate in plane stress, elastic and perfectly plastic; the half of the hole towards the edge is pushed by a rigid pin
    (free to slide along it). The load levels off at the collapse load."""
    import gmsh
    gmsh.initialize(); gmsh.option.setNumber("General.Terminal", 0); gmsh.model.add("p")
    occ, r, back = gmsh.model.occ, d / 2, 4 * d + 20
    plate = occ.addRectangle(-back, 0, 0, back + e, w / 2)
    occ.cut([(2, plate)], [(2, occ.addDisk(0, 0, 0, r, r))]); occ.synchronize()
    gmsh.model.mesh.setSize(gmsh.model.getEntities(0), 3.0)
    f = gmsh.model.mesh.field
    k = f.add("MathEval"); f.setString(k, "F", f"{r / 9}+0.10*Max(0, Sqrt(x*x+y*y)-{max(e, d)})"); f.setAsBackgroundMesh(k)
    for o in ("Mesh.MeshSizeFromPoints", "Mesh.MeshSizeExtendFromBoundary", "Mesh.MeshSizeFromCurvature"):
        gmsh.option.setNumber(o, 0)
    gmsh.model.mesh.generate(2); gmsh.model.mesh.setOrder(2)
    tags, xyz, _ = gmsh.model.mesh.getNodes()
    kinds, ids, nodes = gmsh.model.mesh.getElements(2)
    gmsh.finalize()
    xyz = xyz.reshape(-1, 3)
    order = {int(n): i + 1 for i, n in enumerate(tags)}
    tri = np.array([order[int(n)] for n in nodes[0]]).reshape(-1, 6)
    pin = [i + 1 for i, p in enumerate(xyz) if abs(math.hypot(p[0], p[1]) - r) < 1e-6 and p[0] > 0.02 * r]
    deck = ["*NODE, NSET=ALL", *[f"{i + 1}, {p[0]:.9g}, {p[1]:.9g}, 0" for i, p in enumerate(xyz)], "*ELEMENT, TYPE=CPS6, ELSET=E",
            *[f"{i + 1}, " + ", ".join(map(str, x)) for i, x in enumerate(tri)], "*NSET, NSET=PIN", *[f"{n}," for n in pin],
            "*NSET, NSET=FAR", *[f"{i + 1}," for i, p in enumerate(xyz) if p[0] < -back + 1e-6], "*NSET, NSET=MID",
            *[f"{i + 1}," for i, p in enumerate(xyz) if p[1] < 1e-7],
            "*MATERIAL, NAME=M", "*ELASTIC", "205000., 0.29", "*PLASTIC", f"{sy}, 0.", f"{sy * 1.001}, 1.", "*SOLID SECTION, ELSET=E, MATERIAL=M", f"{t}",
            "*BOUNDARY", "FAR, 1, 1", "MID, 2, 2", "*STEP, INC=400", "*STATIC", "0.02, 1., 1e-6, 0.05", "*BOUNDARY", f"PIN, 1, 1, {0.06 * d}",
            "*NODE PRINT, NSET=PIN, TOTALS=ONLY, FREQUENCY=1", "RF", "*END STEP"]
    dat = _cli(["ccx", "job"], {"job.inp": "\n".join(deck) + "\n"}, "job.dat")
    force = [abs(float(line.split()[0])) for line in dat.splitlines() if re.match(r"^\s+-?\d\.\d+E[+-]\d+\s+-?\d\.\d+E[+-]\d+\s+-?\d\.\d+E[+-]\d+\s*$", line)]
    return 2 * max(force)


def bearing_tearout_refs(c: dict) -> dict:
    return {"CalculiX": [_collapse_calculix(*x) for x in c["cases_width_thickness_hole_edge"]]}
