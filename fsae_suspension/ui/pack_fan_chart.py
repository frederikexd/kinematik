# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/pack_fan_chart.py — the fan's curve against the battery pack's, in the battery cooling panel
# ============================================================================
"""Where the fan's curve meets the pack's: how much air the fan moves, and how much of it goes between the cells. The
numbers come from suspension/pack_fan.py. They are estimates from published correlations, not a measured pack."""
from __future__ import annotations

import numpy as np

from suspension import pack_fan as _pf
from suspension.provenance import graded

BG, INK, MUTED, GRID = "#0e1117", "#efefef", "#9c9c9c", "#2a2d33"
FAN, CLOSED, OPEN = "#338ced", "#efefef", "#e76624"


def airflow_figure(layout, fan, bypass=None, free_cfm=None, opening_cm2=0.0, air=None):
    """Plotly figure of static pressure (Pa) against total airflow (cfm): the fan, the pack with its open channels
    closed and, with a `bypass`, the pack as it is. The marks are the airflows the pack gets. For fans behind an opening
    (`PackFan.through_opening`), `free_cfm` is their airflow with nothing in front of them and `opening_cm2` its area. `air` carries the
    cell's diameter and length."""
    import plotly.graph_objects as go
    closed = _pf.pack_airflow(layout, fan, air)
    is_open = bypass is not None and bypass.count > 0 and bypass.width_mm > 0
    end = float(fan.curve()[0][-1])
    free = free_cfm or end
    top = 1.05 * float(np.max(fan.curve()[1]))
    flow = np.union1d(np.linspace(0.0, end, 121), fan.curve()[0])            # keeps the corners of an entered curve
    pack = np.array([_pf.pack_pressure_pa(q, layout, air) for q in flow])
    fig = go.Figure()

    def line(x, y, name, colour):
        fig.add_trace(go.Scatter(x=x, y=y, name=name, mode="lines", line=dict(color=colour, width=2.5),
                                 hovertemplate="%{x:.0f} cfm, %{y:.0f} Pa<extra>" + name + "</extra>"))

    def mark(x, y, text, colour, ay):
        fig.add_trace(go.Scatter(x=[x], y=[y], mode="markers", showlegend=False, hoverinfo="skip",
                                 marker=dict(size=13, color=colour, line=dict(color=BG, width=2))))
        fig.add_annotation(x=x, y=y, text=text, showarrow=True, arrowhead=0, arrowwidth=1, arrowcolor=MUTED,
                           standoff=8, ax=0, ay=ay, bgcolor=BG, borderpad=4,
                           font=dict(color=INK, size=14))

    line(flow, [fan.pressure_pa(q) for q in flow], f"Fan, in {fan.air_c:g} °C air" + (f", through {opening_cm2:g} cm²" if opening_cm2 else ""), FAN)
    line(flow, pack, "Pack, open channels closed off" if is_open else "Pack", CLOSED)
    cells, title = closed.cfm, f"{round(closed.cfm)} of the fan's {round(free)} cfm goes between the cells"
    if is_open:
        r = _pf.pack_airflow(layout, fan, air, bypass=bypass)
        total = r.cfm + r.bypass_cfm
        channels = f"{bypass.count} open {bypass.width_mm:g} mm channel" + ("s" if bypass.count > 1 else "")
        line(flow + [_pf.bypass_cfm(p, layout, bypass, air) for p in pack], pack, "Pack, " + channels, OPEN)
        # below the crossing there is room between the two curves, unless it sits near the axis
        mark(total, r.pressure_pa, f"<b>{round(total)} cfm</b> from the fan:<br>{round(r.cfm)} between the cells, "
                                   f"{round(total) - round(r.cfm)} around them", OPEN,
             62 if r.pressure_pa > 0.27 * top else -58)
        cells = r.cfm
        title = f"With {channels}, {round(cells)} cfm goes between the cells instead of {round(closed.cfm)}"
    mark(closed.cfm, closed.pressure_pa, f"<b>{round(closed.cfm)} cfm</b>,<br>all between the cells", CLOSED, -96)
    fig.update_layout(
        title=dict(text=f"<b>{title}</b><br><span style='font-size:13px;color:{MUTED}'>KinematiK: {layout.rows} cells "
                        f"across, {layout.cols} rows along the air, {layout.cell.pitch_mm:g} mm pitch. Between the cells: "
                        + graded(round(cells), "estimate", "cfm", digits=3, limited_by="published correlations")
                        + "</span>", x=0.02, y=0.95, font=dict(color=INK, size=19)),
        height=520, margin=dict(l=70, r=30, t=120, b=60), paper_bgcolor=BG, plot_bgcolor=BG, font=dict(color=MUTED),
        legend=dict(orientation="h", x=0.0, y=1.02, yanchor="bottom", font=dict(color=INK, size=13)),
        xaxis=dict(title="Total airflow (cfm)", range=[0, 1.02 * free], gridcolor=GRID, zeroline=False),
        yaxis=dict(title="Static pressure (Pa)", range=[0, top], gridcolor=GRID, zeroline=False))
    return fig


def render(layout, fan, bypass=None, key: str = "pcm_fan_chart", free_cfm=None, opening_cm2=0.0,
           air=None) -> None:
    """Draw the chart in the app. The camera button saves it as a picture."""
    import streamlit as st
    st.plotly_chart(airflow_figure(layout, fan, bypass, free_cfm, opening_cm2, air), width="stretch", key=key, theme=None,
                    config={"displaylogo": False,
                            "toImageButtonOptions": {"filename": "kinematik_battery_airflow", "scale": 2}})
