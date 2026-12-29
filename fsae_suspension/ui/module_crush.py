# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/module_crush.py — the battery module's structure at 40 g, in the Accumulator view
# ============================================================================
"""Panel for suspension/module_crush.py: does a module's own structure keep the cells from being crushed at 40 g? It
asks for what the SES asks and gives the SES's column math, with a cautious second factor next to it. A hand calculation,
not a measured module; the panel says so."""
from __future__ import annotations

from suspension import module_crush as _mc
from suspension import rulebook as _rulebook
from suspension.provenance import graded

PLATES, BOX, OWN = "Separate flat plates", "Plates joined into a box", "I know the area and I"
OWN_MATERIAL = "My own values"
NAMES = {"longitudinal": "Lengthwise (40 g)", "lateral": "Sideways (40 g)", "vertical": "Up and down (20 g)"}
#: Example module in mm: length in this direction, then the width of the plates that run along it.
EXAMPLE = {"longitudinal": (300.0, 70.0), "lateral": (150.0, 70.0), "vertical": (70.0, 150.0)}
#: Example pack: how many modules long, wide and high.
EXAMPLE_ROW = {"longitudinal": ("Modules long", 2), "lateral": ("Modules wide", 4), "vertical": ("Modules high", 1)}


def verdict(r: _mc.DirectionResult) -> tuple[str, str]:
    """Streamlit message type and text for one direction's result: red when it fails the SES's column math, yellow when
    it only passes with rigidly held ends, green when it passes both ways."""
    cols = "1 column carries" if r.columns == 1 else f"{r.columns} columns carry"
    ses, low = (graded(f, "estimate", digits=max(2, len(str(int(f))))) for f in (r.factor, r.cautious_factor))
    words = (f"**SES column math: {'passes' if r.factor >= 1.0 else 'too weak'}, factor {ses}.** {cols} "
             f"{round(r.strength_n)} N before {r.limited_by}, the load is {round(r.load_n)} N. ")
    if r.longest_mm > 0:
        words += f"It can be {'over 1 m' if r.longest_mm > 1000.0 else f'up to {int(r.longest_mm)} mm'} long.\n\n"
    else:
        words += "It needs more area: it is too weak at any length.\n\n"
    words += f"**If the ends can rotate: factor {low}**, limited by {r.cautious_limited_by}."
    if r.factor < 1.0:
        return "error", words
    return ("success" if r.cautious_factor >= 1.0 else "warning"), words


def _sections(d: str, st, key: str):
    length, width = EXAMPLE[d]
    shape = st.selectbox("Shape", [PLATES, BOX, OWN], key=f"{key}_{d}_shape")
    length = st.number_input("Length in this direction (mm)", 5.0, 1000.0, length, 5.0, key=f"{key}_{d}_len")
    if shape == BOX:
        w = st.number_input("Box width (mm)", 5.0, 1000.0, width, 1.0, key=f"{key}_{d}_bw")
        h = st.number_input("Box height (mm)", 5.0, 1000.0, 70.0, 1.0, key=f"{key}_{d}_bh")
        t = st.number_input("Wall thickness (mm)", 0.2, 50.0, 3.0, 0.1, key=f"{key}_{d}_bt")
        return [_mc.hollow_box(w, h, t)], length
    n = int(st.number_input("How many separate ones", 1, 40, 2, 1, key=f"{key}_{d}_n"))
    if shape == PLATES:
        w = st.number_input("Plate width (mm)", 1.0, 1000.0, width, 1.0, key=f"{key}_{d}_w",
                            help="Only what runs the whole length without a break. If there are holes, leave out their "
                                 "whole width.")
        t = st.number_input("Plate thickness (mm)", 0.2, 50.0, 6.0, 0.1, key=f"{key}_{d}_t")
        return [_mc.flat_plate(w, t)] * n, length
    a = st.number_input("Area of the smallest (mm²)", 1.0, 1e5, 420.0, 10.0, key=f"{key}_{d}_a")
    i = st.number_input("Its smallest moment of inertia (mm⁴)", 1.0, 1e8, 1260.0, 10.0, key=f"{key}_{d}_i")
    return [_mc.Section(a, i)] * n, length


def render(cells_kg_per_module: float = 0.0, key: str = "_mcr") -> None:
    """Draw the panel. `cells_kg_per_module` (kg) is shown next to the mass, 0 to leave it out."""
    import streamlit as st
    with st.expander("🧱 Module structure at 40 g (are the cells protected from crushing?)"):
        if _rulebook.current().key != "fsae":
            st.info("This follows Formula SAE's rule and spreadsheet. The Formula Student rules ask for the same 40, 40 "
                    "and 20 g on the battery container, its mounts and every cell's mounting (T 3.3.1, EV 5.5.8), and you "
                    "show that in your own way.")
        st.caption("Formula SAE Rules 2027, F.10.3: a module's own structure, without the cells and the container, must "
                   "keep the cells from being crushed. Only a cross section that runs the whole length counts. This gives "
                   "the same column math as the 2027 SES, before you fill it in. It does not replace the SES and has "
                   "not been compared with a measured module.")
        c = st.columns(2)
        kg = c[0].number_input("Mass of one module, everything in it (kg)", 0.1, 50.0, _mc.MODULE_MAX_KG, 0.1, key=key + "_kg",
                               help="Cells, busbars and structure. Starts at the most the rules allow.")
        mat = c[1].selectbox("Material at 60 °C", [*_mc.MATERIALS_60C, OWN_MATERIAL], key=key + "_mat",
                             help="Stiffness and yield strength from the SES's list. A printed part is weaker across its "
                                  "layers.")
        if mat == OWN_MATERIAL:
            c = st.columns(2)
            e = c[0].number_input("Stiffness E at 60 °C (MPa)", 100.0, 300000.0, 15000.0, 100.0, key=key + "_e")
            s = c[1].number_input("Yield strength at 60 °C (MPa)", 1.0, 2000.0, 150.0, 5.0, key=key + "_s",
                                  help="The first knee of the curve, along the direction of the load.")
        else:
            e, s = _mc.MATERIALS_60C[mat]
        rows = {}
        for col, (d, (name, n)) in zip(st.columns(3), EXAMPLE_ROW.items()):
            rows[d] = int(col.number_input(name, 1, 20, n, 1, key=f"{key}_{d}_row", help="How the modules stand in the "
                                           "pack. The last one in a row takes the push of all the others."))
        if cells_kg_per_module > 0:
            st.caption(f"The cells alone are {graded(cells_kg_per_module, 'estimate', 'kg', digits=2)} per module in the "
                       "pack above. Busbars and structure come on top.")
        if kg > _mc.MODULE_MAX_KG:
            st.warning(f"The rules allow at most {int(_mc.MODULE_MAX_KG)} kg per module.")
        for col, d in zip(st.columns(3), _mc.RULE_G):
            with col:
                st.markdown(f"**{NAMES[d]}**")
                try:
                    secs, length = _sections(d, st, key)
                    r = _mc.check_direction(d, kg, secs, length, e, s, modules_in_row=rows[d])
                except ValueError as err:
                    st.error(f"Check the sizes: {err}.")
                    continue
                kind, words = verdict(r)
                getattr(st, kind)(words)
        st.caption("The SES counts both ends of a plate as held rigidly and passes at a factor of 1. A plate in a slot or on "
                   "one bolt can rotate, and then buckles at down to a quarter of that load: the second factor. It also "
                   "checks thin box walls, which the SES does not. Plates only count as a box if they are joined along their "
                   "whole length, and the joint has to hold too. Not checked here: joints, the module's attachments and "
                   "the container. If you test a spare module instead (F.10.3.5), the load shown is what it has to take at "
                   "60 °C without cracking or bending for good. At room temperature the SES asks for more.")
