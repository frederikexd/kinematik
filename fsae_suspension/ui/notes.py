# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/notes.py — the Notes tab: notes between the subteams, typed or spoken
# ============================================================================
"""The Notes tab: post a note to another subteam, read the ones for you, or record one. The speech part is in ui/voice.py."""
from __future__ import annotations

# Raw-audio size cap for persisting a memo INSIDE a note. Notes live in
# project.json (rewritten wholesale on save) and in Supabase rows, so the
# backup must stay small: ~2.5 MB raw ≈ a few minutes of phone-quality audio
# ≈ ~3.4 MB as base64 in the store. Bigger memos still prefill the text and
# stay playable in-session; they just aren't embedded in the shared store.
_VM_NOTE_EMBED_CAP = 2_500_000


def render(app, NOTE_POLL_SECONDS):
    """Draw the tab. `NOTE_POLL_SECONDS` is how often other people's notes are looked for (s)."""
    import datetime as _datetime
    import streamlit as st
    from suspension import integration as integ_mod
    from ui.voice import _vm_fmt_dur
    _active_workspace_ctx = app.active_workspace_ctx
    _make_shared_store = app.make_shared_store
    shared_scope_active = app.shared_scope_active

    # Lead Notes are a CROSS-WORKSPACE shared surface: every read, post,
    # resolve/reopen, and read-receipt below goes through the shared-scope
    # store, so a note posted in one workspace is seen from all of them.
    nstore = _make_shared_store()

    # The lead is looking at the notes — clear the unread badge for this session
    # and treat everything currently on disk as seen.
    st.session_state["_notes_unread"] = 0
    st.session_state["_notes_seen_ids"] = {n.id for n in nstore.notes}
    # Full authoritative read here; adopt its version so the poller doesn't
    # immediately repeat the expensive read on its next tick.
    st.session_state["_notes_version"] = nstore.read_version()

    # Record a READ RECEIPT for this viewer so the people who posted notes can
    # see their note actually reached someone. The viewer label is the lead's
    # typed name if they've given one (persisted in n_author), else a stable
    # per-session id. We only write back to shared storage when something
    # actually changed, to avoid hammering Supabase on every rerun.
    _viewer = (st.session_state.get("n_author") or "").strip()
    if not _viewer:
        _sid = st.session_state.get("_viewer_sid")
        if not _sid:
            _sid = "guest-" + _datetime.datetime.now().strftime("%H%M%S%f")
            st.session_state["_viewer_sid"] = _sid
        _viewer = _sid
    if nstore.mark_note_seen(_viewer):
        nstore.save()

    st.markdown('<p class="hint">Cross-team notes between leads — for keeping '
                'interfaces from going stale. Unlike Discord, a note here is addressed '
                'to a team, has an open/resolved status, and lives next to the work in '
                '<code>project.json</code>. <b>The way you out-integrate a richer team '
                'is by never letting two finished parts surprise each other.</b></p>',
                unsafe_allow_html=True)

    team_keys = list(integ_mod.TEAMS.keys())
    # Open-item summary across all teams
    open_counts = {t: nstore.open_note_count(t) for t in team_keys}
    open_counts = {t: c for t, c in open_counts.items() if c > 0}
    if open_counts:
        chips = " ".join(
            f"<span class='tag warn'>{integ_mod.TEAMS[t]['label']}: {c} open</span>"
            for t, c in open_counts.items())
        st.markdown(f"<div style='margin:.3rem 0 .6rem;'>{chips}</div>",
                    unsafe_allow_html=True)

    with st.expander("🟢 Post a note", expanded=True):
      pc = st.columns([1.2, 1.2, 1.2])
      n_from = pc[0].selectbox("From", team_keys,
                               format_func=lambda k: integ_mod.TEAMS[k]["label"], key="n_from")
      n_to = pc[1].selectbox("To", ["all"] + team_keys,
                             format_func=lambda k: "All teams" if k == "all"
                             else integ_mod.TEAMS[k]["label"], key="n_to")
      n_author = pc[2].text_input("Your name", key="n_author")
      _compose_note(app, NOTE_POLL_SECONDS, n_author, n_from, n_to, nstore)

      st.markdown("---")
      fcol1, fcol2 = st.columns([1.5, 3])
      view_team = fcol1.selectbox("Show notes for", ["all teams"] + team_keys,
                                  format_func=lambda k: "All notes" if k == "all teams"
                                  else integ_mod.TEAMS[k]["label"], key="n_view")
      show_resolved = fcol2.checkbox("Show resolved", value=False, key="n_showres")

      if view_team == "all teams":
          notes = sorted(nstore.notes, key=lambda n: n.ts, reverse=True)
      else:
          notes = nstore.notes_for(view_team)
      if not show_resolved:
          notes = [n for n in notes if n.status == "open"]

      if not notes:
          st.markdown('<p class="hint">No notes yet. When a check in TEAM FIT or '
                      'a suspension change affects another team, post a note here so '
                      'their lead sees it the next time they open the tool.</p>',
                      unsafe_allow_html=True)
      else:
          for n in notes:
              fclr = integ_mod.TEAMS.get(n.from_team, {}).get("color", "#888")
              tclr = integ_mod.TEAMS.get(n.to_team, {}).get("color", "#888") \
                  if n.to_team != "all" else "#8d99a6"
              to_label = "All teams" if n.to_team == "all" \
                  else integ_mod.TEAMS.get(n.to_team, {}).get("label", n.to_team)
              from_label = integ_mod.TEAMS.get(n.from_team, {}).get("label", n.from_team)
              badges = ""
              if n.urgent:
                  badges += "<span class='tag bad'>urgent</span> "
              if n.is_request:
                  badges += "<span class='tag warn'>action requested</span> "
              if n.status == "resolved":
                  badges += "<span class='tag good'>resolved</span> "
              _nvm = getattr(n, "voice_memo", None) or {}
              if _nvm.get("b64"):
                  badges += "<span class='tag'>🎙️ voice backup</span> "
              meta = f"{from_label} → {to_label} · {n.ts.replace('T',' ')[:16]}"
              if n.author:
                  meta += f" · {n.author}"
              # Read-receipt line: who has opened the tab and seen this note. This
              # is the concrete signal that a posted note actually reached other
              # leads — not just that it saved. The author is excluded by
              # mark_note_seen, so this only ever shows *other* people.
              _seen = getattr(n, "seen_by", {}) or {}
              if _seen:
                  _names = sorted(_seen.keys())
                  _seen_by = ", ".join(_names[:4])
                  if len(_names) > 4:
                      _seen_by += f" +{len(_names) - 4} more"
                  seen_line = (f"<br><span class='tag good' style='margin-top:.25rem;"
                               f"display:inline-block;'>✓ Seen by {_seen_by}</span>")
              else:
                  seen_line = ("<br><span class='hint' style='font-size:.8rem;'>"
                               "○ Not yet opened by anyone else</span>")
              st.markdown(
                  f"<div class='card' style='margin:.3rem 0; border-left:3px solid {fclr};'>"
                  f"<div style='margin-bottom:.2rem;'>{badges}</div>"
                  f"<span style='font-size:.95rem;'>{n.message}</span><br>"
                  f"<span class='hint'>{meta}</span>{seen_line}</div>",
                  unsafe_allow_html=True)
              # 🎙️ Voice-memo backup: the note text is what leads read; the
              # original recording is right here if anyone doubts the wording.
              if _nvm.get("b64"):
                  with st.expander(
                          f"🎙️ Voice memo backup — "
                          f"{_nvm.get('name', 'recording')}"
                          f"{_vm_fmt_dur(_nvm.get('dur'))}", expanded=False):
                      import base64 as _b64d
                      try:
                          _nvm_audio = _b64d.b64decode(_nvm["b64"])
                          st.audio(_nvm_audio,
                                   format=_nvm.get("mime", "audio/wav"))
                          st.download_button(
                              "⬇ Original recording", _nvm_audio,
                              file_name=f"lead_note_{n.id}."
                                        f"{_nvm.get('ext', 'wav')}",
                              mime=_nvm.get("mime", "audio/wav"),
                              key=f"vmdl_{n.id}")
                          st.caption("This note was spoken — the recording is "
                                     "the source of truth if the text reads "
                                     "off.")
                      except Exception:
                          st.caption("Backup audio couldn't be decoded.")
              bc = st.columns([1, 6])
              if n.status == "open":
                  if bc[0].button("Mark resolved", key=f"res_{n.id}"):
                      nstore.resolve_note(n.id)
                      nstore.save()
                      st.session_state["_notes_version"] = nstore.read_version()
                      st.rerun()
              else:
                  if bc[0].button("Reopen", key=f"reo_{n.id}"):
                      nstore.reopen_note(n.id)
                      nstore.save()
                      st.session_state["_notes_version"] = nstore.read_version()
                      st.rerun()


def _compose_note(app, NOTE_POLL_SECONDS, n_author, n_from, n_to, nstore):
    """Write or speak a note and post it; other notes are looked for every `NOTE_POLL_SECONDS` s."""
    import streamlit as st
    from suspension import integration as integ_mod, project as project_mod
    _active_workspace_ctx, shared_scope_active = app.active_workspace_ctx, app.shared_scope_active

    # 🎙️ Speak the note instead of typing it — record here or drop a memo
    # file; the transcript prefills the box and the audio posts with the
    # note as backup. Must sit ABOVE the text_area so the transcript can be
    # written into "n_msg" before that widget is instantiated on this run
    # (Streamlit's widget-state rule).
    try:
        _render_voice_note_dock(app, "n_msg", key_prefix="n_vm",
                                surface="lead_notes")
    except Exception as _nvm_err:
        st.caption(f"Voice-memo dock unavailable "
                   f"({type(_nvm_err).__name__}) — typing works as normal.")
    n_msg = st.text_area("Note", key="n_msg", height=80,
                         placeholder="e.g. Upright moved 8 mm inboard — recheck caliper clearance")
    fc = st.columns([1, 1, 3])
    n_req = fc[0].checkbox("Requests action", key="n_req")
    n_urg = fc[1].checkbox("Urgent", key="n_urg")
    if st.button("Post note", key="n_post"):
        if n_msg.strip():
            # If this note was spoken, embed the ORIGINAL recording as its
            # backup (base64, capped in size) so it persists to the shared
            # store with the note — the audio is the source of truth if the
            # transcription was off. Never let backup handling block a post.
            _vm_field = {}
            try:
                _vm_pend = st.session_state.get("n_vm_backup") or {}
                _vm_raw = _vm_pend.get("data", b"")
                if _vm_raw and len(_vm_raw) <= _VM_NOTE_EMBED_CAP:
                    import base64 as _b64
                    _vm_field = {
                        "name": _vm_pend.get("name", "voice memo"),
                        "ext": _vm_pend.get("ext", "wav"),
                        "mime": _vm_pend.get("mime", "audio/wav"),
                        "dur": _vm_pend.get("dur"),
                        "when": _vm_pend.get("when", ""),
                        "engine": _vm_pend.get("engine"),
                        "b64": _b64.b64encode(_vm_raw).decode("ascii"),
                    }
            except Exception:
                _vm_field = {}
            _new_note = project_mod.Note(
                from_team=n_from, to_team=n_to, message=n_msg.strip(),
                author=n_author, is_request=n_req, urgent=n_urg,
                voice_memo=_vm_field)
            st.session_state.pop("n_vm_backup", None)
            nstore.add_note(_new_note)
            _ok = nstore.save()
            # Remember this id as ours so the poller doesn't toast us our own
            # note, and mark it seen. Everyone ELSE's session will pick it up
            # off disk on their next poll (within NOTE_POLL_SECONDS) and toast.
            st.session_state.setdefault("_my_posted_note_ids", set()).add(_new_note.id)
            st.session_state.setdefault("_notes_seen_ids", set()).add(_new_note.id)
            # We just wrote; adopt the new store version as our high-water mark
            # so THIS session's poller short-circuits instead of re-reading a
            # note we already know about. Other sessions still see the change.
            st.session_state["_notes_version"] = nstore.read_version()
            _recipients = ("all teams" if n_to == "all"
                           else integ_mod.TEAMS.get(n_to, {}).get("label", n_to))
            _shared = type(nstore.backend).__name__ in ("SupabaseBackend", "WorkspaceScopedSupabaseBackend")
            if _ok and _shared:
                # Genuinely delivered: written to the shared store every other
                # session polls, so their poller will toast them within
                # NOTE_POLL_SECONDS. This is the real "it reached other users".
                _scope_note = ""
                if _active_workspace_ctx() is not None and not shared_scope_active():
                    _scope_note = (" (this workspace only — ecosystem-wide "
                                   "sharing isn't provisioned yet, see "
                                   "shared_scope.sql)")
                st.session_state["_last_post_confirm"] = (
                    f"✅ Posted to shared storage — {_recipients} will be "
                    f"notified within {NOTE_POLL_SECONDS}s{_scope_note}, and "
                    "you'll see “Seen by” below once they open this tab.")
                st.toast(f"Delivered — {_recipients} will be notified.", icon="✅")
            elif _ok and not _shared:
                # Saved, but only to local/ephemeral storage — on Streamlit Cloud
                # other users run a different process and will NEVER see this.
                # Do not pretend it was delivered.
                st.session_state["_last_post_confirm"] = (
                    "⚠ Saved to LOCAL storage only — other leads will NOT see "
                    "this note. Supabase isn't the active backend, so notes "
                    "don't sync across users on Streamlit Cloud.")
                st.warning(st.session_state["_last_post_confirm"])
            else:
                st.session_state["_last_post_confirm"] = (
                    "⚠ Note could NOT be written to shared storage, so other "
                    f"leads won't be notified. ({getattr(nstore, 'save_error', 'unknown error')}) "
                    "Check the Supabase config so notes sync across users.")
                st.warning(st.session_state["_last_post_confirm"])
            st.rerun()
        else:
            st.warning("Write a note before posting.")

    # Persisted delivery confirmation from the last post (survives the st.rerun
    # above, which a transient st.warning would not). Shown until the next post.
    _confirm = st.session_state.get("_last_post_confirm")
    if _confirm:
        if _confirm.startswith("✅"):
            st.success(_confirm)
        else:
            st.warning(_confirm)


def _render_voice_note_dock(app, target_key, *, key_prefix, surface='lead_notes'):
    """🎙️ Speak a Lead Note instead of typing it — record right here OR drop
    in a voice-memo file. Two things happen:

      1. PREFILL — the transcript is written into the note text box
         (`st.session_state[target_key]`), so the lead just tweaks and posts.
         An empty box is filled; typed text gets the transcript appended.
      2. BACKUP — the newest recording/upload is held as the PENDING backup in
         `st.session_state[f"{key_prefix}_backup"]`; when the note is posted,
         the post handler embeds it (base64) in the Note's `voice_memo` field,
         so the ORIGINAL audio travels with the note into project.json /
         Supabase. If the transcript was off, the spoken word is still there.

    MUST be rendered ABOVE the target text_area (Streamlit forbids changing a
    widget's state once it's instantiated). Captures are content-digest
    de-duplicated, so reruns — including the rerun after posting — never
    re-prefill or re-attach. Pure Python: st.audio_input + st.file_uploader
    + stdlib only.
    """
    import streamlit as st
    from ui.voice import _VM_AUDIO_TYPES, _VM_MIME, _vm_digest, _vm_engine_available, _vm_fmt_dur, _vm_mic_permission_dialog, _vm_stt_allowed, _vm_transcribe, _vm_wav_duration
    _do_rerun = app.do_rerun

    if not _vm_stt_allowed(surface):
        return
    _pend_key = f"{key_prefix}_backup"
    _done = st.session_state.setdefault(f"{key_prefix}_done", set())

    _caps = []  # (name, bytes, ext) captured this run
    _rc, _uc = st.columns(2)
    with _rc:
        if hasattr(st, "audio_input"):
            _mic_key = f"{key_prefix}_mic_ok"
            if st.session_state.get(_mic_key):
                # Permission granted (this session) → the recorder exists.
                _rec = st.audio_input(
                    "🔴 Record the note", key=f"{key_prefix}_rec",
                    help="Records from your microphone, right in the browser. "
                         "Stop, listen back, and the note text fills itself "
                         "in — the recording rides along with the post as "
                         "backup.")
                if _rec is not None:
                    _caps.append(("recorded note", _rec.getvalue(), "wav"))
                if st.button("🔇 Disable microphone",
                             key=f"{key_prefix}_mic_off",
                             help="Hide the recorder again for this session. "
                                  "Anything already captured stays."):
                    st.session_state[_mic_key] = False
                    _do_rerun()
            elif st.session_state.get(f"{_mic_key}_inline_confirm"):
                # Fallback for Streamlit builds without st.dialog: an explicit
                # inline confirm instead of a modal — never silently enable.
                st.caption("Recording uses your microphone; your browser will "
                           "also ask for permission. Enable the recorder?")
                _ic = st.columns(2)
                if _ic[0].button("✅ Allow", key=f"{_mic_key}_inline_yes"):
                    st.session_state[_mic_key] = True
                    st.session_state.pop(f"{_mic_key}_inline_confirm", None)
                    _do_rerun()
                if _ic[1].button("Not now", key=f"{_mic_key}_inline_no"):
                    st.session_state.pop(f"{_mic_key}_inline_confirm", None)
                    _do_rerun()
            else:
                # No permission yet → no mic widget on the page at all. The
                # pop-up appears when the lead asks to record, and stays
                # mounted (the `_asking` flag) until explicitly answered —
                # so its buttons still work after any rerun, and dismissing
                # it with ✕ just re-asks next time rather than silently
                # granting anything.
                if st.button("🔴 Record the note",
                             key=f"{key_prefix}_mic_ask",
                             help="Opens a permission pop-up first — the "
                                  "microphone is only used after you allow "
                                  "it."):
                    st.session_state[f"{_mic_key}_asking"] = True
                if st.session_state.get(f"{_mic_key}_asking"):
                    _vm_mic_permission_dialog(_mic_key)
                st.caption("Asks for microphone permission before recording.")
        else:
            st.caption("In-browser recording needs Streamlit ≥ 1.39 — "
                       "use the uploader instead.")
    with _uc:
        _up = st.file_uploader(
            "🎙️ …or drop a voice memo", type=_VM_AUDIO_TYPES,
            accept_multiple_files=False, key=f"{key_prefix}_up",
            help="Voice Memos (iPhone .m4a), Android recordings, WhatsApp "
                 "voice notes — the transcript prefills the note and the "
                 "audio is kept with it as backup.")
        if _up is not None and _up.getvalue():
            import os as _os
            _root, _ext = _os.path.splitext(_up.name)
            _caps.append(((_root or "voice memo").replace("_", " ").strip(),
                          _up.getvalue(), (_ext or ".wav").lstrip(".").lower()))

    for _name, _data, _ext in _caps:
        _dig = _vm_digest(_data)
        if _dig in _done:
            continue
        _done.add(_dig)
        _txt, _eng = "", None
        if _vm_engine_available():
            with st.spinner(f"Transcribing “{_name}”…"):
                _t, _eng = _vm_transcribe(_data, f"note.{_ext}")
            _txt = (_t or "").strip()
        if _txt:
            _cur = (st.session_state.get(target_key) or "").strip()
            st.session_state[target_key] = (
                _cur + "\n\n" + _txt) if _cur else _txt
        # Newest capture becomes the pending backup for the next post.
        import datetime as _dt
        st.session_state[_pend_key] = {
            "name": _name, "ext": _ext,
            "mime": _VM_MIME.get(_ext, "audio/wav"),
            "digest": _dig, "data": _data,
            "dur": _vm_wav_duration(_data) if _ext == "wav" else None,
            "when": f"{_dt.datetime.now():%Y-%m-%d %H:%M}",
            "engine": _eng,
        }
        if _txt:
            st.success(f"Note prefilled from “{_name}”"
                       f"{f' ({_eng})' if _eng else ''} — tweak below; the "
                       f"recording posts with the note as backup.")
        elif _vm_engine_available():
            st.warning("Couldn't transcribe this one — type the note below; "
                       "the recording still posts with it as backup.")
        else:
            st.caption("Speech-to-text isn't available on this deployment, so "
                       "the text box can't fill itself — type the note below; "
                       "the recording still posts with it as backup. (The "
                       "offline engine ships in requirements-pinned.txt as "
                       "`vosk` + `imageio-ffmpeg`; add them to enable "
                       "transcription — the model self-installs on first use.)")

    # The pending backup: show it, let the lead listen back or detach it.
    _pend = st.session_state.get(_pend_key)
    if _pend:
        _bc = st.columns([6, 1])
        _over = len(_pend.get("data", b"")) > _VM_NOTE_EMBED_CAP
        _bc[0].caption(
            f"🎙️ Attached to the next post as backup: "
            f"**{_pend.get('name', 'memo')}**{_vm_fmt_dur(_pend.get('dur'))}"
            + (" — ⚠ over the ~2.5 MB cap, too big to store with the note; "
               "the text still posts normally." if _over else ""))
        if _bc[1].button("🗑", key=f"{key_prefix}_detach",
                         help="Detach the audio backup (the text you see in "
                              "the note box stays)."):
            st.session_state.pop(_pend_key, None)
            _do_rerun()
        try:
            st.audio(_pend["data"], format=_pend.get("mime", "audio/wav"))
        except Exception:
            pass
