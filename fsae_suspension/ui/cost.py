# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/cost.py — the Cost tab: what the car costs, part by part
# ============================================================================
"""The Cost tab: a table of parts with material and process, and the total against the budget."""
from __future__ import annotations


def render():
    """Draw the tab. Mass in kg, material rates in $/kg, process times in hours."""
    import plotly.graph_objects as go
    import streamlit as st
    from suspension import analytics as _axn
    from suspension import interfaces as interfaces_mod

    try:
      # Standardized catalog rates (FSAE-cost-scale, editable in the UI). Material
      # $/kg by class; process rates per the cost tables; assembly labour $/hr.
      _MAT_RATES = {
          "Aluminium (6061/7075)": 12.0, "Steel (mild/4130)": 6.0,
          "Carbon fibre / composite": 90.0, "Titanium": 60.0,
          "Plastic / polymer": 15.0, "Electronics / PCB": 120.0,
          "Battery cells": 110.0, "Rubber / tyre": 18.0, "Other": 20.0,
      }
      # default material + make/buy guess per commodity, so the seed is sensible
      _COMMODITY_SEED = {
          "suspension": ("Steel (mild/4130)", "Make"),
          "aerodynamics": ("Carbon fibre / composite", "Make"),
          "powertrain": ("Electronics / PCB", "Buy"),
          "cooling": ("Aluminium (6061/7075)", "Make"),
          "electrics": ("Battery cells", "Buy"),
          "brakes": ("Steel (mild/4130)", "Buy"),
          "chassis": ("Steel (mild/4130)", "Make"),
          "data-acquisition": ("Electronics / PCB", "Buy"),
      }
      _PROC_RATES = dict(hole=0.35, cut=0.20, bend=0.05, labour_hr=35.0, machine_hr=70.0)

      st.markdown(
          '<p class="hint" style="margin:0 0 6px;">The FSAE <b>Cost event</b>, without the '
          'blank-sheet pain. KinematiK seeds a starter Bill of Materials from the masses '
          'every subsystem already declared in <b>INTEGRATION</b>, pre-fills standardized '
          'catalog costs, and lets you edit every row inline. It rolls up per commodity and '
          'against your target, so material and manufacturing choices show up as dollars.</p>',
          unsafe_allow_html=True)

      # ---- seed / load the BOM ------------------------------------------- #
      import pandas as _pd_c
      _led_c = interfaces_mod.IntegrationLedger.from_dict(st.session_state.ledger)

      def _seed_bom():
          rows = []
          for s in interfaces_mod.SUBSYSTEMS:
              it = _led_c.get(s)
              mass = float(getattr(it, "mass_kg", 0.0) or 0.0) if it else 0.0
              mat, mk = _COMMODITY_SEED.get(s, ("Other", "Make"))
              rate = _MAT_RATES.get(mat, 20.0)
              rows.append(dict(
                  Commodity=s.replace("-", " ").title(),
                  Part=f"{s.replace('-', ' ').title()} assembly",
                  Qty=1,
                  Material=mat,
                  **{"Mass (kg)": round(mass, 2)},
                  **{"Material $/kg": rate},
                  **{"Process $": 0.0},
                  **{"Fastener $": 0.0},
                  Make_Buy=mk))
          return rows

      if "cost_bom" not in st.session_state:
          st.session_state.cost_bom = _seed_bom()

      tc = st.columns([1, 1, 2])
      if tc[0].button("↻ Re-seed from declared masses", key="cost_reseed",
                      help="Rebuild the starter BOM from the latest INTEGRATION masses. "
                           "Your manual edits are replaced."):
          st.session_state.cost_bom = _seed_bom()
          st.rerun()
      if tc[1].button("+ Add blank part", key="cost_addrow"):
          st.session_state.cost_bom.append(dict(
              Commodity="Suspension", Part="New part", Qty=1, Material="Other",
              **{"Mass (kg)": 0.0}, **{"Material $/kg": 20.0}, **{"Process $": 0.0},
              **{"Fastener $": 0.0}, Make_Buy="Make"))
          st.rerun()
      _target = tc[2].number_input("Cost target ($)", 1000.0, 50000.0,
                                   value=float(st.session_state.get("cost_target", 12000.0)),
                                   step=250.0, key="cost_target",
                                   help="Your team's cost ceiling. The roll-up flags if you're over.")

      st.markdown('<p class="hint" style="margin:8px 0 2px;">Edit any cell. '
                  '<b>Part cost = Qty × (Mass × Material $/kg + Process $ + Fastener $)</b>. '
                  'Add holes/cuts/bends as Process $ using the catalog rates below.</p>',
                  unsafe_allow_html=True)

      _df = _pd_c.DataFrame(st.session_state.cost_bom)
      _edited = st.data_editor(
          _df, width='stretch', num_rows="dynamic", key="cost_editor",
          column_config={
              "Commodity": st.column_config.SelectboxColumn(
                  "Commodity", options=[s.replace("-", " ").title()
                                        for s in interfaces_mod.SUBSYSTEMS], required=True),
              "Material": st.column_config.SelectboxColumn(
                  "Material", options=list(_MAT_RATES.keys()), required=True),
              "Make_Buy": st.column_config.SelectboxColumn(
                  "Make/Buy", options=["Make", "Buy"], required=True),
              "Qty": st.column_config.NumberColumn("Qty", min_value=1, step=1),
              "Mass (kg)": st.column_config.NumberColumn("Mass (kg)", min_value=0.0, step=0.1, format="%.2f"),
              "Material $/kg": st.column_config.NumberColumn("Material $/kg", min_value=0.0, step=1.0, format="$%.0f"),
              "Process $": st.column_config.NumberColumn("Process $", min_value=0.0, step=1.0, format="$%.2f"),
              "Fastener $": st.column_config.NumberColumn("Fastener $", min_value=0.0, step=0.5, format="$%.2f"),
          })
      # persist edits
      st.session_state.cost_bom = _edited.to_dict("records")

      # ---- roll-up -------------------------------------------------------- #
      _ed = _edited.copy()
      for c, d in [("Qty", 1), ("Mass (kg)", 0.0), ("Material $/kg", 0.0),
                   ("Process $", 0.0), ("Fastener $", 0.0)]:
          _ed[c] = _pd_c.to_numeric(_ed[c], errors="coerce").fillna(d)
      _ed["Part $"] = _ed["Qty"] * (_ed["Mass (kg)"] * _ed["Material $/kg"]
                                    + _ed["Process $"] + _ed["Fastener $"])
      _total = float(_ed["Part $"].sum())
      _by_comm = _ed.groupby("Commodity")["Part $"].sum().sort_values(ascending=False)

      rc = st.columns(3)
      rc[0].metric("Total car cost", f"${_total:,.0f}",
                   delta=f"${_total-_target:,.0f} vs target",
                   delta_color=("inverse" if _total > _target else "normal"))
      rc[1].metric("Parts in BOM", f"{len(_ed)}")
      rc[2].metric("Most expensive commodity",
                   _by_comm.index[0] if len(_by_comm) else "—",
                   f"${_by_comm.iloc[0]:,.0f}" if len(_by_comm) else None)

      gcol = st.columns([3, 2])
      # bar: cost by commodity
      fcost = go.Figure(go.Bar(
          x=_by_comm.values, y=_by_comm.index, orientation="h",
          marker_color="#37e0d0", text=[f"${v:,.0f}" for v in _by_comm.values],
          textposition="auto"))
      fcost.update_layout(
          title="Cost by commodity", xaxis_title="cost ($)", height=320,
          paper_bgcolor="rgba(0,0,0,0)", plot_bgcolor="rgba(0,0,0,0)",
          font=dict(color="#cdd6df", size=11), margin=dict(l=0, r=0, t=36, b=0))
      fcost.update_yaxes(autorange="reversed")
      gcol[0].plotly_chart(fcost, width='stretch', key="cost_by_comm")
      # make vs buy split
      _mb = _ed.groupby("Make_Buy")["Part $"].sum()
      fpie = go.Figure(go.Pie(
          labels=_mb.index.tolist(), values=_mb.values.tolist(), hole=0.5,
          marker=dict(colors=["#ffb02e", "#5ad17a"])))
      fpie.update_layout(
          title="Make vs Buy ($)", height=320,
          paper_bgcolor="rgba(0,0,0,0)", font=dict(color="#cdd6df", size=11),
          margin=dict(l=0, r=0, t=36, b=0), legend=dict(bgcolor="rgba(0,0,0,0)"))
      gcol[1].plotly_chart(fpie, width='stretch', key="cost_makebuy")

      if _total > _target:
          st.warning(f"Over target by ${_total-_target:,.0f}. The bar chart shows where the "
                     "money is — usually a composite or machined-aluminium choice. Try a "
                     "cheaper material class or a Buy part to see the cost drop live.")
      else:
          st.success(f"Under the ${_target:,.0f} target with ${_target-_total:,.0f} to spare.")

      # ---- catalog rates (editable reference) + export ------------------- #
      with st.expander("Standardized cost catalog (the rates the cells use)", expanded=False):
          st.markdown("**Material $/kg** — " + " · ".join(
              f"{k.split()[0]} ${v:.0f}" for k, v in _MAT_RATES.items()))
          st.markdown(f"**Process rates** — hole ${_PROC_RATES['hole']:.2f} · "
                      f"cut ${_PROC_RATES['cut']:.2f} · bend ${_PROC_RATES['bend']:.2f} · "
                      f"assembly labour ${_PROC_RATES['labour_hr']:.0f}/hr · "
                      f"machining ${_PROC_RATES['machine_hr']:.0f}/hr")
          st.caption("Add a part's holes/cuts/bends/labour into its Process $ cell, e.g. "
                     "8 holes × $0.35 + 18 min CNC × ($70/60) = $23.80. These mirror the "
                     "FSAE cost-table style; swap in your competition's exact catalog numbers.")

      _csv = _ed[["Commodity", "Part", "Qty", "Material", "Mass (kg)",
                  "Material $/kg", "Process $", "Fastener $", "Make_Buy", "Part $"]].to_csv(index=False)
      if st.download_button("⬇ Export BOM as CSV", _csv, file_name="kinematik_cost_bom.csv",
                            mime="text/csv", key="cost_export",
                            help="The full Bill of Materials, ready to drop into your cost report."):
          try:
              _axn.export("cost", "bom_csv")
              _axn.complete("cost", "export_bom")
          except Exception:
              pass
      st.caption("Hierarchy follows the FSAE cost report: System (Commodity) → Part → "
                 "Material / Process / Fastener. Mark each part Make or Buy; the roll-up "
                 "and charts update live so the cost of every engineering choice is visible.")
    except Exception as _ecost:
      st.error(f"Could not build the cost workspace: {_ecost}")
