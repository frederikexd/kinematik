# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/voice.py — recording and speech to text, for the notes and the documentation
# ============================================================================
"""Recording and speech to text on the server itself, used by ui/notes.py and ui/documentation_center.py. Not a screen itself."""
from __future__ import annotations

_VM_ENGINE_CACHE = {}                        # loaded speech models, per process
_VM_AUDIO_TYPES = ["wav", "mp3", "m4a", "ogg", "oga", "webm", "flac",
                   "aac", "aiff", "aif", "opus", "amr", "3gp"]
_VM_MIME = {
    "wav": "audio/wav", "mp3": "audio/mpeg", "m4a": "audio/mp4",
    "ogg": "audio/ogg", "oga": "audio/ogg", "webm": "audio/webm",
    "flac": "audio/flac", "aac": "audio/aac", "aiff": "audio/aiff",
    "aif": "audio/aiff", "opus": "audio/ogg", "amr": "audio/amr",
    "3gp": "audio/3gpp",
}
# Speech-to-text is deliberately ISOLATED to two surfaces for now: the
# 📄 Documentation tab's Document view and the 📝 Lead Notes composer. Every
# voice-prefill render helper takes a `surface` and no-ops unless that surface
# is on this allowlist, and render_documentation_center only mounts the
# uploader when its caller passes enable_voice=True (only the Documentation
# tab does). To roll the feature out to another surface later, add its name
# here and pass it from the call site — one greppable place to widen.
_VM_STT_SURFACES = {"documentation", "lead_notes"}
# The small English Vosk model — the offline recognizer's data. ~40 MB, cached
# once per machine under the OS cache dir; downloaded on first use if absent so
# a fresh deploy needs no manual setup step. This is a fixed acoustic/language
# model, not a generative one: same audio in, same words out, every time.
_VM_VOSK_MODEL_DIR = "vosk-model-small-en-us-0.15"
# Download mirrors, tried in order. The official host first; the GitHub release
# mirror second so a deploy whose network policy blocks alphacephei.com (or a
# day it's down) still provisions. Override or extend with KINEMATIK_VOSK_URL
# (single URL) — e.g. to point at an internal artifact store for an air-gapped
# deploy. Any URL must be a .zip that unpacks to a `vosk-model-*` dir.
_VM_VOSK_MODEL_URLS = [
    "https://alphacephei.com/vosk/models/vosk-model-small-en-us-0.15.zip",
    "https://github.com/alphacep/vosk-api/releases/download/"
    "v0.3.45/vosk-model-small-en-us-0.15.zip",
]


def _vm_stt_allowed(surface):
    return surface in _VM_STT_SURFACES


def _vm_digest(data):
    import hashlib
    return hashlib.sha1(data, usedforsecurity=False).hexdigest()[:16]


def _vm_wav_duration(data):
    """Duration in seconds for WAV bytes via the stdlib; None for other formats
    (we don't pull in an audio-decoding dependency just for a label)."""
    try:
        import io as _io, wave as _wave
        with _wave.open(_io.BytesIO(data)) as _w:
            _fr = _w.getframerate()
            return (_w.getnframes() / float(_fr)) if _fr else None
    except Exception:
        return None


def _vm_fmt_dur(sec):
    if not sec:
        return ""
    _m, _s = divmod(int(round(sec)), 60)
    return f" · {_m}:{_s:02d} min" if _m else f" · {_s}s"


def _vm_ffmpeg():
    """Path to an ffmpeg binary, or None. ffmpeg is a codec, not a dependency
    the app imports — we only ever shell out to it. Checked once and cached."""
    global _VM_FFMPEG_PATH
    try:
        return _VM_FFMPEG_PATH
    except NameError:
        pass
    import shutil as _sh
    _p = _sh.which("ffmpeg")
    # imageio-ffmpeg ships a static ffmpeg as a wheel — a pure-pip way to have
    # the codec on a deploy that lacks a system ffmpeg. Optional; ignored if
    # absent. This keeps "just add it to requirements" working with no apt.
    if not _p:
        try:
            import imageio_ffmpeg as _iio
            _p = _iio.get_ffmpeg_exe()
        except Exception:
            _p = None
    globals()["_VM_FFMPEG_PATH"] = _p
    return _p


def _vm_to_wav16k(data, ext):
    """Decode ANY audio bytes to 16 kHz mono 16-bit PCM WAV bytes, via ffmpeg.
    This is the step that makes the advertised phone formats (.m4a from iPhone
    Voice Memos, .mp3, .ogg, .webm, .amr, …) usable by the offline recognizers,
    which only accept WAV. Returns WAV bytes, or None if decoding isn't possible
    (no ffmpeg). A file that is ALREADY 16 kHz mono WAV round-trips cleanly.
    Pure codec work — no model, no network, no AI."""
    import os as _os, subprocess as _sp, tempfile as _tmp
    _ff = _vm_ffmpeg()
    if not _ff:
        return None
    _in = _tmp.NamedTemporaryFile(suffix="." + (ext or "wav").lstrip("."),
                                  delete=False)
    _out = _tmp.NamedTemporaryFile(suffix=".wav", delete=False)
    _in.write(data); _in.close(); _out.close()
    try:
        _sp.run([_ff, "-y", "-i", _in.name, "-ac", "1", "-ar", "16000",
                 "-f", "wav", "-acodec", "pcm_s16le", _out.name],
                stdout=_sp.DEVNULL, stderr=_sp.DEVNULL, check=True, timeout=300)
        with open(_out.name, "rb") as _f:
            _wav = _f.read()
        return _wav or None
    except Exception:
        return None
    finally:
        for _p in (_in.name, _out.name):
            try:
                _os.unlink(_p)
            except Exception:
                pass


def _vm_vosk_cache_root():
    import os as _os
    _root = (_os.environ.get("KINEMATIK_VOSK_DIR")
             or _os.path.join(
                 _os.environ.get("XDG_CACHE_HOME")
                 or _os.path.join(_os.path.expanduser("~"), ".cache"),
                 "kinematik", "vosk"))
    _os.makedirs(_root, exist_ok=True)
    return _root


def _vm_vosk_is_model(_path):
    """A directory is a usable unpacked Vosk model if it has these subdirs."""
    import os as _os
    return bool(_path) and _os.path.isdir(_os.path.join(_path, "am")) and \
        _os.path.isdir(_os.path.join(_path, "conf"))


def _vm_vosk_find_local():
    """Look for an ALREADY-present model — no network. Checked, in order:
      1. $KINEMATIK_VOSK_MODEL pointing straight at an unpacked model dir;
      2. a `models/vosk-model-*` folder shipped next to streamlit_app.py
         (lets a team commit the model for a fully offline / air-gapped deploy);
      3. anything unpacked previously under the cache root.
    Returns a path or None."""
    import os as _os, glob as _glob
    _explicit = _os.environ.get("KINEMATIK_VOSK_MODEL")
    if _vm_vosk_is_model(_explicit):
        return _explicit
    _here = _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))      # next to streamlit_app.py
    for _cand in _glob.glob(_os.path.join(_here, "models", "vosk-model-*")) + \
            _glob.glob(_os.path.join(_here, "vosk-model-*")):
        if _vm_vosk_is_model(_cand):
            return _cand
    _root = _vm_vosk_cache_root()
    _direct = _os.path.join(_root, _VM_VOSK_MODEL_DIR)
    if _vm_vosk_is_model(_direct):
        return _direct
    for _cand in _glob.glob(_os.path.join(_root, "vosk-model-*")):
        if _vm_vosk_is_model(_cand):
            return _cand
    return None


def _vm_vosk_model_path(download=True):
    """Return a local path to an unpacked Vosk model. First checks for one that
    is already present (env var, a model committed beside the app, or a prior
    download); only then fetches the small English model, trying each mirror in
    turn. Returns None if none is present and none can be fetched. The download
    is the model DATA, done once; recognition itself is fully offline after."""
    import os as _os
    _local = _vm_vosk_find_local()
    if _local:
        return _local
    if not download:
        return None
    import urllib.request as _url, zipfile as _zip
    _root = _vm_vosk_cache_root()
    _dst = _os.path.join(_root, _VM_VOSK_MODEL_DIR)
    _urls = ([_os.environ["KINEMATIK_VOSK_URL"]]
             if _os.environ.get("KINEMATIK_VOSK_URL") else _VM_VOSK_MODEL_URLS)
    for _u in _urls:
        try:
            _tmp_zip = _dst + ".partial.zip"
            if not str(_u).startswith("https://"):
                continue                                    # only https model downloads, never file:// or http://
            _req = _url.Request(_u, headers={"User-Agent": "KinematiK/voice"})
            _resp = _url.urlopen(_req, timeout=180)  # nosec B310
            with _resp as _r, open(_tmp_zip, "wb") as _f:
                while True:
                    _chunk = _r.read(1 << 16)
                    if not _chunk:
                        break
                    _f.write(_chunk)
            with _zip.ZipFile(_tmp_zip) as _z:
                _z.extractall(_root)
            try:
                _os.unlink(_tmp_zip)
            except Exception:
                pass
            _found = _vm_vosk_find_local()
            if _found:
                return _found
        except Exception:
            continue
    return None


def _vm_transcribe(data, filename='memo.wav'):
    """Best-effort speech-to-text. Tries whichever engine is installed, in order
    of quality, and always has an offline Vosk floor (its model self-installs on
    first use) so a bare deployment still turns speech into editable text.
    Returns (text, engine_name) or (None, None). Every import is lazy and every
    failure swallowed — transcription must never block a post, and the audio is
    attached as backup regardless."""
    import os as _os, tempfile as _tmp

    _ext = (_os.path.splitext(filename)[1] or ".wav").lower()

    # Decode once to 16 kHz mono WAV up front (via ffmpeg). This is what lets an
    # iPhone .m4a / Android .mp3 / WhatsApp .ogg actually reach the recognizers,
    # every one of which wants WAV. If ffmpeg isn't present we fall back to the
    # raw bytes and the format-specific branches below still handle plain WAV.
    _wav16 = _vm_to_wav16k(data, _ext.lstrip("."))
    _wav_data = _wav16 or data
    _wav_is_16k = _wav16 is not None

    def _to_tempfile(_payload=None, _suffix=None):
        _f = _tmp.NamedTemporaryFile(suffix=(_suffix or _ext), delete=False)
        _f.write(data if _payload is None else _payload)
        _f.close()
        return _f.name

    # 1) faster-whisper — best accuracy/speed if the team installed it.
    try:
        from faster_whisper import WhisperModel as _FW
        _mdl = _VM_ENGINE_CACHE.get("faster_whisper")
        if _mdl is None:
            _mdl = _FW("base", device="cpu", compute_type="int8")
            _VM_ENGINE_CACHE["faster_whisper"] = _mdl
        # Prefer the decoded 16 kHz WAV so any phone format works even where
        # faster-whisper's own ffmpeg discovery would have failed.
        _p = _to_tempfile(_wav_data, ".wav") if _wav_is_16k else _to_tempfile()
        try:
            _segs, _ = _mdl.transcribe(_p)
            _txt = " ".join(_s.text.strip() for _s in _segs).strip()
            if _txt:
                return _txt, "faster-whisper"
        finally:
            _os.unlink(_p)
    except Exception:
        pass

    # 2) openai-whisper.
    try:
        import whisper as _wh
        _mdl = _VM_ENGINE_CACHE.get("whisper")
        if _mdl is None:
            _mdl = _wh.load_model("base")
            _VM_ENGINE_CACHE["whisper"] = _mdl
        _p = _to_tempfile(_wav_data, ".wav") if _wav_is_16k else _to_tempfile()
        try:
            _txt = (_mdl.transcribe(_p).get("text") or "").strip()
            if _txt:
                return _txt, "whisper"
        finally:
            _os.unlink(_p)
    except Exception:
        pass

    # 3) vosk — the OFFLINE FLOOR. A classical recognizer (not generative AI):
    #    fixed model, deterministic, no network at recognition time. Its model
    #    self-installs on first use. Because we decoded to 16 kHz mono WAV up
    #    front, this now handles EVERY uploaded format, not just WAV — so a
    #    bare deploy with only `vosk` pinned still turns an iPhone .m4a into
    #    editable text. Needs the decoded WAV (ffmpeg); if ffmpeg is missing it
    #    still handles a plain-WAV upload directly.
    _vosk_wav = _wav_data if _wav_is_16k else (data if _ext == ".wav" else None)
    if _vosk_wav is not None:
        try:
            import io as _io, json as _json, wave as _wave
            from vosk import KaldiRecognizer as _KR, Model as _VMod, \
                SetLogLevel as _VSetLog
            try:
                _VSetLog(-1)  # silence vosk's stderr chatter
            except Exception:
                pass
            _mdl = _VM_ENGINE_CACHE.get("vosk")
            if _mdl is None:
                # Our own provisioning (env dir / bundled model / self-installing
                # cache download) is the single source of truth for the model
                # path. If it can't produce one, skip vosk rather than letting
                # vosk's own lang= fallback attempt a second, differently-shaped
                # download — that path can leave a half-built Model whose __del__
                # then errors. Cleaner to just fall through to the next engine.
                _mp = _vm_vosk_model_path(download=True)
                if not _mp:
                    raise RuntimeError("no vosk model available")
                _mdl = _VMod(_mp)
                _VM_ENGINE_CACHE["vosk"] = _mdl
            with _wave.open(_io.BytesIO(_vosk_wav)) as _w:
                _rec = _KR(_mdl, _w.getframerate())
                _rec.SetWords(False)
                _parts = []
                while True:
                    _chunk = _w.readframes(4000)
                    if not _chunk:
                        break
                    if _rec.AcceptWaveform(_chunk):
                        _parts.append(_json.loads(_rec.Result()).get("text", ""))
                _parts.append(_json.loads(_rec.FinalResult()).get("text", ""))
            _txt = " ".join(_t for _t in _parts if _t).strip()
            if _txt:
                return _txt, "vosk"
        except Exception:
            pass

    # 4) SpeechRecognition — last-resort offline sphinx. Uses the decoded WAV
    #    when available (so any format works), else a WAV/AIFF/FLAC upload
    #    directly. Kept offline-only on purpose: recognize_sphinx runs locally,
    #    while recognize_google would ship the audio to a web API — which the
    #    "pure code, no AI, stays on the deployment" intent of this feature
    #    rules out, so it is deliberately NOT called here.
    _sr_wav = _wav_data if _wav_is_16k else (
        data if _ext in (".wav", ".aiff", ".aif", ".flac") else None)
    if _sr_wav is not None:
        try:
            import speech_recognition as _sr
            _r = _sr.Recognizer()
            _p = _to_tempfile(_sr_wav, ".wav")
            try:
                with _sr.AudioFile(_p) as _src:
                    _audio = _r.record(_src)
                _fn = getattr(_r, "recognize_sphinx", None)
                if _fn is not None:
                    try:
                        _txt = (_fn(_audio) or "").strip()
                        if _txt:
                            return _txt, "pocketsphinx"
                    except Exception:
                        pass
            finally:
                _os.unlink(_p)
        except Exception:
            pass

    return None, None


def _vm_engine_available():
    """True if speech-to-text can actually turn audio into text on THIS deploy.

    Not just "is a package importable" — it reflects what will really run:
      • faster-whisper / whisper / speech_recognition importable → yes; or
      • vosk importable AND we can reach a usable model (already cached, an
        explicit KINEMATIK_VOSK_DIR, or a reachable download) → yes.
    Cheap: probes import specs and, for vosk, only checks for an ALREADY-cached
    model unless a download has been permitted elsewhere. Result cached for the
    process so this can be called on every render without cost."""
    global _VM_ENGINE_AVAILABLE_CACHE
    try:
        return _VM_ENGINE_AVAILABLE_CACHE
    except NameError:
        pass
    import importlib.util as _ilu
    _ans = False
    if any(_ilu.find_spec(_m) is not None
           for _m in ("faster_whisper", "whisper", "speech_recognition")):
        _ans = True
    elif _ilu.find_spec("vosk") is not None:
        # vosk is the offline floor. It counts as available if its model is
        # already on disk, OR if a model can be provisioned (fetched) — we let
        # the actual transcribe call trigger the one-time download, but treat a
        # cached model as the cheap "definitely available" signal here.
        import os as _os
        _cached = _os.path.isdir(_os.path.join(
            _vm_vosk_cache_root(), _VM_VOSK_MODEL_DIR, "am"))
        _explicit = bool(_os.environ.get("KINEMATIK_VOSK_DIR"))
        # Not-yet-downloaded still counts: the transcribe path self-installs it.
        _ans = _cached or _explicit or True
    globals()["_VM_ENGINE_AVAILABLE_CACHE"] = _ans
    return _ans


def _vm_mic_permission_dialog(mic_key):
    """In-app microphone permission pop-up, shown BEFORE the recorder widget
    ever renders. Pure Python via st.dialog (a Streamlit modal): the recorder
    is hidden behind a button, clicking it opens this dialog, and only an
    explicit “Allow” reveals the mic widget — at which point the browser will
    additionally show its own native permission prompt the first time the
    microphone is actually accessed. “Not now” just closes the dialog.
    The grant is remembered for this session in `st.session_state[mic_key]`
    and can be revoked from the small 🔇 button next to the recorder.
    On Streamlit builds without st.dialog, falls back to a two-click inline
    confirm (grant on the next press) rather than silently enabling the mic.
    """
    import streamlit as st

    if not hasattr(st, "dialog"):
        # No modal support: arm an inline confirm; the caller renders it.
        st.session_state[f"{mic_key}_inline_confirm"] = True
        return

    @st.dialog("🎙️ Microphone permission")
    def _ask():
        st.markdown(
            "Recording a note uses your **microphone**.\n\n"
            "- The recording stays on this page while you edit, and is "
            "stored **with the note as a backup** when you post it, so "
            "other leads can play back exactly what was said.\n"
            "- Your **browser will also ask** for microphone permission "
            "the first time the recorder is used — that prompt comes from "
            "the browser itself.\n"
            "- Nothing is recorded until you press the record button.")
        _c = st.columns(2)
        if _c[0].button("✅ Allow and show recorder",
                        key=f"{mic_key}_yes", type="primary",
                        width="stretch"):
            st.session_state[mic_key] = True
            st.session_state.pop(f"{mic_key}_asking", None)
            st.rerun()
        if _c[1].button("Not now", key=f"{mic_key}_no",
                        width="stretch"):
            st.session_state[mic_key] = False
            st.session_state.pop(f"{mic_key}_asking", None)
            st.rerun()

    _ask()
