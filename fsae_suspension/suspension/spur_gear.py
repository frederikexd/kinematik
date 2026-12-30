# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""One spur gear stage, or one planetary stage: tooth bending, tooth contact, shaft and bearing screens.

Follows the AGMA method as Shigley sets it out (chapter 14), for standard external spur gears at 20 degrees
without profile shift. The bending geometry factor J is not read from a chart: it is calculated from the tooth a
rack cutter makes, with the load at the highest point of single tooth contact, as AGMA 908 does. It reads within 4 % of Shigley's chart for 17 and 52 teeth.

Not modelled: profile shift, helix angle, tip relief, scuffing, oil temperature, housing and shaft deflection,
rim thickness, and noise. The load distribution factor is an estimate for an ordinary enclosed unit, so a pass
here is a reason to continue with FEA and a gear maker, not a release. Units: mm, N, MPa, N*m (torque), rev/min.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

PHI = math.radians(20.0)
THINNING = 0.024                    # tooth thinning for backlash, in modules (AGMA 908)
IN = 25.4
# mesh alignment factor C_ma = A + B F + C F^2, F in inches (Shigley table 14-9)
ALIGNMENT = {"commercial": (0.127, 0.0158, -0.930e-4), "precision": (0.0675, 0.0128, -0.926e-4)}


@dataclass(frozen=True)
class GearStage:
    """A pinion driving a gear. Module and face width in mm; Qv is the AGMA quality number (5 to 11)."""
    module_mm: float
    z_pinion: int
    z_gear: int
    face_mm: float
    qv: float = 10.0
    overload: float = 1.25
    size: float = 1.0
    enclosure: str = "precision"
    dedendum: float = 1.40          # of the cutter, in modules (whole depth 2.4, as Shigley fig. 14-6)
    tip_radius: float = 0.35        # of the cutter, in modules

    def __post_init__(self):
        if min(self.z_pinion, self.z_gear) < 17:
            raise ValueError("Fewer than 17 teeth at 20 degrees are undercut; this model has no profile shift.")
        if self.module_mm <= 0.0 or self.face_mm <= 0.0:
            raise ValueError("Module and face width must be positive (mm).")

    @property
    def ratio(self) -> float:
        """Gear ratio, gear teeth over pinion teeth (dimensionless)."""
        return self.z_gear / self.z_pinion

    @property
    def d_pinion_mm(self) -> float:
        """Pinion pitch diameter in mm."""
        return self.module_mm * self.z_pinion

    @property
    def d_gear_mm(self) -> float:
        """Gear pitch diameter in mm."""
        return self.module_mm * self.z_gear

    @property
    def center_distance_mm(self) -> float:
        """Distance between the two shafts in mm."""
        return 0.5 * (self.d_pinion_mm + self.d_gear_mm)


def fillet_points(z: int, dedendum: float = 1.40, tip_radius: float = 0.35, n: int = 4001) -> tuple:
    """Root fillet of a rack-cut tooth, in modules: half thickness and radius from the gear centre."""
    r, h0 = z / 2.0, dedendum - tip_radius
    x0 = math.pi / 4.0 + THINNING / 2.0 - h0 * math.tan(PHI) - tip_radius / math.cos(PHI)
    # the cutter corner makes the fillet from the root circle (x = 0) to where it meets the straight flank
    x = np.linspace(0.0, h0 / math.tan(PHI), n)
    c = np.hypot(x, h0)
    px, py = x * (1.0 + tip_radius / c), r - h0 * (1.0 + tip_radius / c)
    turn = (x - x0) / r + math.pi / z
    return np.abs(px * np.cos(turn) - py * np.sin(turn)), px * np.sin(turn) + py * np.cos(turn)


def bending_factor_j(z: int, z_mate: int, dedendum: float = 1.40, tip_radius: float = 0.35) -> float:
    """AGMA bending geometry factor J (dimensionless), load at the highest point of single tooth contact."""
    r, r2 = z / 2.0, z_mate / 2.0
    rb, rb2 = r * math.cos(PHI), r2 * math.cos(PHI)
    start = (r + r2) * math.sin(PHI) - math.sqrt((r2 + 1.0) ** 2 - rb2 ** 2)
    arm = start + math.pi * math.cos(PHI)                       # one base pitch further along the line of action
    load = arm / rb - ((math.pi / 2.0 - THINNING) / z + math.tan(PHI) - PHI)
    half, y = fillet_points(z, dedendum, tip_radius)
    h = rb / math.cos(load) - y
    i = int(np.argmin(half ** 2 / h))                           # the inscribed (Lewis) parabola touches here
    s, hf = 2.0 * float(half[i]), float(h[i])
    form = math.cos(PHI) / math.cos(load) / (6.0 * hf / s ** 2 - math.tan(load) / s)
    h0 = dedendum - tip_radius
    rf = tip_radius + h0 ** 2 / (r + h0)
    kf = (0.331 - 0.436 * PHI) + (s / rf) ** (0.324 - 0.492 * PHI) * (s / hf) ** (0.261 + 0.545 * PHI)
    return form / kf


def dynamic_factor(pitch_speed_ms: float, qv: float = 10.0) -> float:
    """AGMA dynamic factor Kv (dimensionless) at a pitch line speed in m/s."""
    b = 0.25 * (12.0 - qv) ** (2.0 / 3.0)
    a = 50.0 + 56.0 * (1.0 - b)
    return ((a + math.sqrt(200.0 * pitch_speed_ms)) / a) ** b


def load_distribution_factor(face_mm: float, d_pinion_mm: float, enclosure: str = "precision") -> float:
    """AGMA load distribution factor Km (dimensionless); teeth not crowned, gear midway between its bearings."""
    f = face_mm / IN
    c_pf = max(face_mm / (10.0 * d_pinion_mm), 0.05) - 0.025 + (0.0125 * (f - 1.0) if f > 1.0 else 0.0)
    a, b, c = ALIGNMENT[enclosure]
    return 1.0 + c_pf + a + b * f + c * f * f


def tooth_stresses(g: GearStage, torque_nm: float, pinion_rpm: float, e_mpa: float = 206800.0,
                   nu: float = 0.3) -> dict:
    """Bending stress at both tooth roots and contact stress (MPa) for a pinion torque in N*m."""
    ft = 2000.0 * abs(torque_nm) / g.d_pinion_mm
    v = math.pi * g.d_pinion_mm / 1000.0 * pinion_rpm / 60.0
    kv = dynamic_factor(v, g.qv)
    km = load_distribution_factor(g.face_mm, g.d_pinion_mm, g.enclosure)
    load = ft * g.overload * kv * g.size * km
    jp = bending_factor_j(g.z_pinion, g.z_gear, g.dedendum, g.tip_radius)
    jg = bending_factor_j(g.z_gear, g.z_pinion, g.dedendum, g.tip_radius)
    i = math.cos(PHI) * math.sin(PHI) / 2.0 * g.ratio / (g.ratio + 1.0)
    ze = math.sqrt(e_mpa / (2.0 * math.pi * (1.0 - nu ** 2)))
    return {"Ft_N": ft, "Fr_N": ft * math.tan(PHI), "pitch_speed_ms": v, "Kv": kv, "Km": km, "J_pinion": jp,
            "J_gear": jg, "I": i, "bending_pinion_mpa": load / (g.face_mm * g.module_mm * jp),
            "bending_gear_mpa": load / (g.face_mm * g.module_mm * jg),
            "contact_mpa": ze * math.sqrt(load / (g.d_pinion_mm * g.face_mm * i))}


def life_factors(cycles: float) -> tuple[float, float]:
    """AGMA life factors for bending and contact (dimensionless); held at 1 below ten million cycles."""
    n = max(float(cycles), 1e7)
    return min(1.3558 * n ** -0.0178, 1.0), min(1.4488 * n ** -0.023, 1.0)


def bearing_life_hours(load_n: float, c_kn: float, rpm: float, roller: bool = False) -> float:
    """Basic rating life L10 in hours (ISO 281) for a radial load in N, of a ball or a roller bearing."""
    return (1000.0 * c_kn / load_n) ** (10.0 / 3.0 if roller else 3.0) * 1e6 / (60.0 * rpm)


def shaft_safety(bending_nm: float, torque_nm: float, d_mm: float, se_mpa: float, sut_mpa: float, kf: float = 1.0,
                 kfs: float = 1.0, bore_mm: float = 0.0) -> float:
    """Fatigue safety factor of a turning shaft section (DE-Goodman, Shigley eq. 7-7), dimensionless.

    Bending in N*m reverses every turn and the torque in N*m is steady; diameters in mm, strengths in MPa.
    """
    z = math.pi * (d_mm ** 4 - bore_mm ** 4) / (32.0 * d_mm)
    alternating = kf * 1000.0 * abs(bending_nm) / z
    mean = math.sqrt(3.0) * kfs * 1000.0 * abs(torque_nm) / (2.0 * z)
    return 1.0 / (alternating / se_mpa + mean / sut_mpa)


@dataclass(frozen=True)
class PlanetaryStage:
    """Sun driven, ring held, carrier turning the output. Lengths in mm; ``sharing`` is the load on the busiest
    planet over an equal share (1.2 is an estimate for three planets and a sun that is free to center itself)."""
    module_mm: float
    z_sun: int
    z_planet: int
    face_mm: float
    planets: int = 3
    sharing: float = 1.2
    qv: float = 10.0
    overload: float = 1.25

    def __post_init__(self):
        if (self.z_sun + self.z_ring) % self.planets:
            raise ValueError("The planets don't fit at equal angles: sun plus ring teeth must divide by their number.")
        if self.planet_gap_mm <= 0.0:
            raise ValueError("Neighboring planets touch each other.")

    @property
    def z_ring(self) -> int:
        """Number of ring gear teeth (dimensionless)."""
        return self.z_sun + 2 * self.z_planet

    @property
    def ratio(self) -> float:
        """Sun turns for one turn of the carrier (dimensionless)."""
        return 1.0 + self.z_ring / self.z_sun

    @property
    def carrier_radius_mm(self) -> float:
        """Distance from the center to each planet pin in mm."""
        return 0.5 * self.module_mm * (self.z_sun + self.z_planet)

    @property
    def planet_gap_mm(self) -> float:
        """Space between the tips of two neighboring planets in mm."""
        return 2.0 * self.carrier_radius_mm * math.sin(math.pi / self.planets) - self.module_mm * (self.z_planet + 2)


def planetary_stresses(p: PlanetaryStage, torque_nm: float, sun_rpm: float) -> dict:
    """Stresses (MPa), pin load (N) and speeds (rev/min) for a sun torque in N*m, on the busiest planet.

    Each planet tooth is bent both ways in one turn, so compare ``bending_planet_mpa`` with 0.7 of the allowable
    stress. The ring's tooth bending is not calculated; an internal tooth is thicker at its root than the planet's.
    """
    mesh = GearStage(p.module_mm, p.z_sun, p.z_planet, p.face_mm, p.qv, p.overload)
    past_carrier = sun_rpm * (1.0 - 1.0 / p.ratio)
    r = tooth_stresses(mesh, torque_nm / p.planets * p.sharing, past_carrier)
    # same load on the ring side, on a hollow flank: I = cos sin / 2 * u / (u - 1), on the planet's diameter
    u = p.z_ring / p.z_planet
    i_ring = math.cos(PHI) * math.sin(PHI) / 2.0 * u / (u - 1.0)
    ring = r["contact_mpa"] * math.sqrt(p.z_sun * r["I"] / (p.z_planet * i_ring))
    return {"Ft_N": r["Ft_N"], "bending_sun_mpa": r["bending_pinion_mpa"], "bending_planet_mpa": r["bending_gear_mpa"],
            "contact_sun_mpa": r["contact_mpa"], "contact_ring_mpa": ring, "pin_load_N": 2.0 * r["Ft_N"],
            "planet_rpm": past_carrier * p.z_sun / p.z_planet, "carrier_rpm": sun_rpm / p.ratio,
            "carrier_torque_Nm": torque_nm * p.ratio, "ring_torque_Nm": torque_nm * (p.ratio - 1.0)}
