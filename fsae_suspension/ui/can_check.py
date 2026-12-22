# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/can_check.py — "Check your CAN definitions" in the Data Acquisition tab
# ============================================================================
"""
Upload a team's .dbc files and C firmware (or a zip of the repository) and see where the CAN IDs and signals disagree.
All parsing and rules live in suspension/can_check.py; this module reads the uploads and draws (see ui/__init__.py
rules).
"""

from __future__ import annotations

import re

#: level -> (heading, what it means)
_LEVELS = {
    "mismatch": ("❌ Disagrees", "Two definitions contradict each other."),
    "check": ("⚠️ Look at this", "Could be right; only the team knows."),
    "info": ("ℹ️ For information", "Different names or values in different firmware projects."),
}


def escape(text: str) -> str:
    """The text with Markdown's special characters escaped, so names and ranges show as written (unitless)."""
    return re.sub(r"([\\`*_\[\]<>$~|#])", r"\\\1", text)


def _draw(st, finding) -> None:
    st.markdown(f"**{finding.rule}** · {escape(finding.message)}")
    if finding.where:
        st.code("\n".join(finding.where), language=None)


def render():
    """Draw the panel."""
    import streamlit as st

    from suspension import can_check as cc

    with st.expander("🔌 Check your CAN definitions: DBC files against the firmware's IDs", expanded=False):
        st.caption(
            "Upload your .dbc files with the C headers that define your CAN IDs, or a zip of the whole repository. "
            "It lists where they disagree: an ID with no DBC message, a message sitting at another ID than its name "
            "says, two DBC files using one ID, signals that overlap or run past the frame, and ranges the bits "
            "cannot reach. It reads definitions only, not what the code packs and sends or the bus itself, and it "
            "can raise false alarms, so check each finding against the car.")
        uploads = st.file_uploader("DBC files, C sources or a zip", type=["dbc", "h", "c", "hpp", "cpp", "zip"],
                                   accept_multiple_files=True, key="can_check_files")
        st.caption(
            "Files are read in memory and not saved, but on the hosted app they do go to its server. To keep them on "
            "your computer, download suspension/can_check.py and run `python can_check.py path/to/your/repo`.")
        if not uploads:
            return
        files, skipped = cc.unpack((u.name, u.getvalue()) for u in uploads)
        messages, ids, used = cc.read_texts(files)
        if skipped:
            st.warning("Not read: " + escape("; ".join(skipped)))
        if not messages:
            st.info("No DBC messages found, so there is nothing to compare. Add at least one .dbc file.")
            return
        if not ids:
            st.info("No CAN IDs found in C files, so only the DBC files were checked. IDs are read from #define "
                    "lines whose name contains CAN\\_ID, or starts with CAN\\_ and contains \\_TO\\_.")
        findings = sorted(cc.check(messages, ids), key=lambda f: f.rule)
        signals = sum(len(m.signals) for m in messages)
        st.markdown(f"Read **{len(messages)}** DBC messages, **{signals}** signals and **{len(ids)}** firmware IDs "
                    f"from **{len(used)}** files.")
        groups = {level: [f for f in findings if f.level == level] for level in _LEVELS}
        if not groups["mismatch"] and not groups["check"]:
            st.success("No disagreements found. That means the definitions agree, not that the bus works.")
        for level, (heading, meaning) in _LEVELS.items():
            group = groups[level]
            if not group:
                continue
            if level == "info":
                if st.checkbox(f"Show {len(group)} for information", False, key="can_check_info"):
                    st.markdown(f"**{heading}** ({len(group)}): {meaning}")
                    for f in group:
                        _draw(st, f)
                continue
            st.markdown(f"**{heading}** ({len(group)}): {meaning}")
            for f in group:
                _draw(st, f)
        st.download_button("Download the report (text)", cc.format_report(findings, messages, ids),
                           file_name="can_check_report.txt", mime="text/plain", key="can_check_dl")
