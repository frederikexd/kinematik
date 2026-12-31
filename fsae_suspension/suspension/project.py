# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================

"""
Project memory: weight budget, decision log, and handover report.

Two problems this solves for an underfunded team:

  WEIGHT BUDGET — the lightest reliable car is one of the few advantages money
  can't buy. But a budget that lives in one senior's spreadsheet dies when they
  graduate. Here it's a tracked, per-team running total against a target, with
  mass either estimated from CAD volume + material or entered by hand.

  HANDOVER — every year a team loses the *reasoning* behind its car: why the roll
  centre is where it is, why the battery box moved, what didn't work. Incomplete
  handover is how a team repeats last year's mistakes. So decisions are logged as
  they happen, and a one-click report bundles geometry + parts + weight + decisions
  into something next year's team can actually read.

Everything persists to JSON on disk (project.json) so it survives between sessions
and can be committed to the repo — the tool itself becomes the record, not a
person's memory. The report renders to Markdown, PDF, and JSON ("all of the above").
"""

from __future__ import annotations

import os
import json
import datetime as _dt
from dataclasses import dataclass, asdict, field

# Common FSAE materials, kg/m^3 — for CAD-volume mass estimates.
MATERIALS = {
    "Aluminium 6061": 2700, "Aluminium 7075": 2810, "Steel 4130": 7850,
    "Steel mild": 7850, "Titanium Ti-6Al-4V": 4430, "Carbon fibre (laminate)": 1600,
    "CFRP sandwich": 800, "ABS": 1040, "Nylon (3D print)": 1150,
    "PLA": 1240, "Magnesium": 1740, "Copper": 8960, "Other / custom": None,
}

DEFAULT_PROJECT = "project.json"


# --------------------------------------------------------------------------- #
#  Records
# --------------------------------------------------------------------------- #
def _serialize_reports_safe(reports):
    """Serialize report metadata for the project blob. Lazy-imports report_store
    so project.py stays importable even if that module is absent; never raises,
    so a report-serialisation problem can't block saving the rest of the project."""
    try:
        from .report_store import serialize_reports
        return serialize_reports(reports)
    except Exception:
        # tolerate already-dict rows or a missing module: keep dicts, drop the rest
        return [r for r in (reports or []) if isinstance(r, dict)]


def _deserialize_reports_safe(raw):
    """Restore report metadata from the project blob. Never raises — a bad or
    older-schema row is skipped rather than crashing the whole project load."""
    try:
        from .report_store import deserialize_reports
        return deserialize_reports(raw)
    except Exception:
        return []


@dataclass
class WeightItem:
    team: str
    name: str
    mass_g: float
    source: str = "manual"        # "manual" | "cad_estimate"
    material: str = ""
    qty: int = 1
    note: str = ""

    @property
    def total_g(self) -> float:
        return self.mass_g * self.qty


@dataclass
class Decision:
    team: str
    title: str
    rationale: str
    date: str = ""
    author: str = ""
    tags: str = ""
    part: str = ""               # the part/system this decision concerns (e.g. "front upright")

    def __post_init__(self):
        if not self.date:
            self.date = _dt.date.today().isoformat()


@dataclass
class Note:
    """
    A cross-team note between engineering leads. The point isn't chat — it's
    keeping interfaces from going stale. A note addressed to a specific team with
    an open/resolved status is a tracked action item, not a message that scrolls
    away in Discord. That's the difference that stops two finished parts not fitting.
    """
    from_team: str
    to_team: str                 # a team key, or "all"
    message: str
    author: str = ""
    is_request: bool = False     # asks the to_team to do something
    urgent: bool = False
    status: str = "open"         # "open" | "resolved"
    ts: str = ""
    id: str = ""
    # Read receipts: who has opened the Lead Notes tab and seen this note.
    # Keyed by a viewer label (the lead's name, or a session id if unnamed) ->
    # ISO timestamp of first view. Lets the *poster* see "Seen by ..." so they
    # know the note actually reached other leads, not just that it saved.
    seen_by: dict = field(default_factory=dict)
    # Voice-memo backup: when a note was spoken instead of typed, the ORIGINAL
    # recording rides along with the note (base64 audio + metadata: name, ext,
    # mime, dur, when). The transcript in `message` is what leads read; the
    # audio is the source of truth if the transcription was off. Kept small by
    # a size cap at the capture side; empty dict when the note was typed.
    voice_memo: dict = field(default_factory=dict)

    def __post_init__(self):
        if not self.ts:
            self.ts = _dt.datetime.now().isoformat(timespec="seconds")
        if not self.id:
            self.id = _dt.datetime.now().strftime("%Y%m%d%H%M%S%f")
        # Tolerate older rows persisted before seen_by existed / wrong types.
        if not isinstance(self.seen_by, dict):
            self.seen_by = {}
        # Same tolerance for rows persisted before voice_memo existed.
        if not isinstance(self.voice_memo, dict):
            self.voice_memo = {}


@dataclass
class CADFile:
    """
    One entry in the Team CAD library — a shared SolidWorks/STEP/STL/DXF/PNG
    file (or a link to a big assembly that's too large to embed).

    The point is the thing every team loses: "where is everyone else's CAD?"
    A senior's SLDASM lives on their laptop and vanishes at graduation. Here a
    file is published once, tagged by subsystem and uploader, and everyone can
    browse/filter/download it from the shared project store — so next year finds
    the geometry, not a dead Google-Drive link.

    Storage: on the cloud backend a file's bytes live in the private Storage
    bucket CAD_BUCKET (`storage_path`), so the project document and every
    history copy of it stay small; locally (or if the bucket can't be reached)
    they stay embedded as base64 in `data_b64`. Large assemblies are shared as
    a `link` instead. Read the bytes with ProjectStore.cad_bytes().
    """
    name: str                       # original filename, e.g. "front_upright.SLDPRT"
    subsystem: str = "general"      # tag: suspension, chassis, aero, ev, SES, ...
    uploader: str = ""              # who published it
    kind: str = "file"              # "file" (embedded) | "link" (external URL)
    data_b64: str = ""              # base64 payload when kind == "file"
    link: str = ""                  # URL when kind == "link"
    size_bytes: int = 0
    note: str = ""
    ts: str = ""
    id: str = ""
    storage_path: str = ""          # Supabase Storage object once offloaded

    def __post_init__(self):
        if not self.ts:
            self.ts = _dt.datetime.now().isoformat(timespec="seconds")
        if not self.id:
            self.id = _dt.datetime.now().strftime("%Y%m%d%H%M%S%f")

    @property
    def ext(self) -> str:
        return os.path.splitext(self.name)[1].lower().lstrip(".")


CAD_BUCKET = "kinematik-cad"
_CAD_BYTES_CACHE: dict = {}         # storage path -> bytes, per server process


def _cad_object_name(name: str) -> str:
    return "".join(ch if ch.isalnum() or ch in "._-" else "-" for ch in name)[:80] or "file"


# --------------------------------------------------------------------------- #
#  Storage backends — where the project memory actually lives
# --------------------------------------------------------------------------- #
class JSONFileBackend:
    """Default backend: a local JSON file. Perfect for laptops and tests."""

    def __init__(self, path: str):
        self.path = path
        self.degraded_reason = None   # set if we fell back from a failed Supabase

    def read(self) -> dict:
        if os.path.exists(self.path):
            with open(self.path) as f:
                return json.load(f)
        return {}

    def read_version(self):
        """Cheap change-probe for polling: the file's mtime as a string, without
        parsing the JSON. Lets a poll skip the full read when nothing changed.
        Returns None if the file doesn't exist yet. Never raises."""
        try:
            return str(os.path.getmtime(self.path))
        except OSError:
            return None

    def write(self, payload: dict, expected_version=None):
        # expected_version is accepted for interface parity with the Supabase
        # backends but not enforced here: this backend is the single-user local
        # file (laptop/tests), where the store in memory is the only editor.
        # A file that could not be loaded is copied first, or this save would erase what is still in it.
        if os.path.exists(self.path):
            try:
                self.read()
            except (OSError, ValueError) as exc:
                from .unreadable_files import keep_copy
                if keep_copy(self.path) is None:
                    raise OSError(f"{self.path} cannot be read or copied, so nothing was saved over it") from exc
        with open(self.path, "w") as f:
            json.dump(payload, f, indent=2)


# Process-global cache for the full project blob, shared across every browser
# session on this Streamlit server. Maps project_id -> ((project_id, version),
# blob). Keyed on the `updated` version so a change by any editor invalidates it
# for everyone: read() compares the current version (from the cheap probe) to the
# cached key and only re-transfers the full document when they differ. This is
# what stops the ~MB blob being re-pulled from Supabase on every rerun. Not
# @st.cache_data because this module must stay importable in plain scripts/tests
# with no Streamlit runtime; a plain dict gives the same hit/miss behaviour
# without a hard Streamlit dependency.
_project_blob_cache: dict = {}


def _jwt_expiry(key: str):
    """Read the `exp` claim out of a Supabase API key, or None.

    The key is a JWT: three base64url segments. This decodes the payload and
    reads one claim — no signature verification, because the goal is a better
    error message rather than a security decision. Done locally, so it costs no
    network call and works before the first request.

    Reading this matters because an expired key produces PostgREST error
    PGRST303 on write, and the generic advice for a failed write ("check the
    table name, the columns, the row-level-security policy") sends people to
    audit RLS policies for something that is only a stale credential.
    """
    import base64
    import datetime as _dt
    import json as _json
    try:
        parts = str(key).split(".")
        if len(parts) != 3:
            return None
        payload = parts[1]
        payload += "=" * (-len(payload) % 4)
        claims = _json.loads(base64.urlsafe_b64decode(payload).decode("utf-8"))
        exp = claims.get("exp")
        if exp is None:
            return None
        return _dt.datetime.fromtimestamp(int(exp), tz=_dt.UTC)
    except Exception:
        return None


def diagnose_storage_error(exc, *, backend=None) -> str:
    """Turn a storage exception into advice that points at the actual cause.

    Every branch exists because the generic message misdirects for that case.
    An expired token, a missing RLS policy and a broken deployment all surface
    as "could not write project data", and the remedies share nothing.
    """
    import datetime as _dt

    text = str(exc)
    low = text.lower()

    # --- not a storage problem at all --------------------------------------
    # A failed import or missing attribute means the deployed code is broken;
    # it merely surfaces here because the save path is the first thing to touch
    # it. Saying "check your Supabase table" for this wastes real time.
    if ("cannot import name" in low or "no module named" in low
            or "has no attribute" in low):
        return ("This is NOT a storage problem — it is a broken import in the "
                "deployed code, which happens to surface on the save path. "
                "Supabase, the table and its policies are all fine. Check that "
                "every file was copied to the right place: note that this repo "
                "has BOTH a top-level project.py and a suspension/project.py, "
                "and the app imports suspension.project. Overwriting one with "
                "the other removes names the rest of the package depends on.")

    # --- expired credential -------------------------------------------------
    if "pgrst303" in low or "jwt expired" in low:
        msg = ("The Supabase API key has EXPIRED. This is a credential "
               "problem, not a schema or policy problem — the table, its "
               "columns and its row-level-security rules are all irrelevant "
               "here, so do not go looking at them.")
        exp = None
        key = getattr(backend, "key", None)
        if key:
            exp = _jwt_expiry(key)
        if exp:
            now = _dt.datetime.now(_dt.UTC)
            ago = now - exp
            days = ago.days
            msg += (f" The key expired {exp:%Y-%m-%d %H:%M} UTC"
                    + (f", {days} day{'s' if days != 1 else ''} ago."
                       if days >= 1
                       else f", {int(ago.total_seconds() // 3600)}h ago."))
        msg += (" Fix: in the Supabase dashboard go to Project Settings > API, "
                "copy the current anon (or service_role) key, and replace "
                "SUPABASE_KEY in your Streamlit secrets or environment. No "
                "code change is needed.")
        return msg

    if "pgrst301" in low or "jwsinvalid" in low or "invalid jwt" in low:
        return ("The Supabase API key is not a valid token. Check that "
                "SUPABASE_KEY holds the whole key with no line breaks or "
                "surrounding quotes — a truncated paste is the usual cause.")

    if "42p01" in low or "does not exist" in low or "pgrst205" in low:
        table = getattr(backend, "TABLE", "kinematik_project")
        return (f"The table '{table}' was not found. Create it with columns "
                f"id text primary key, data jsonb, updated timestamptz, and "
                f"confirm SUPABASE_URL points at the right project.")

    if "42501" in low or "row-level security" in low or "rls" in low:
        table = getattr(backend, "TABLE", "kinematik_project")
        return (f"A row-level-security policy on '{table}' is refusing the "
                f"write. Either add a policy permitting insert/update for this "
                f"key's role, or use the service_role key for server-side "
                f"writes.")

    if any(t in low for t in ("timed out", "timeout", "connection",
                              "name resolution", "getaddrinfo", "ssl")):
        return ("Could not reach Supabase. This looks like a network problem "
                "rather than a configuration one; the saved-in-session copy is "
                "intact and a retry may simply work.")

    if "413" in low or "too large" in low or "payload" in low:
        return ("The project document was rejected as too large. Trim stored "
                "history or move large artefacts out of the project blob.")

    table = getattr(backend, "TABLE", "kinematik_project")
    return (f"Unrecognised storage error. Worth checking, in this order: that "
            f"the deployed code imports cleanly, that the API key is current, "
            f"that the table '{table}' exists with columns (id text, data "
            f"jsonb), and only then its row-level-security policy.")


class StaleWriteError(RuntimeError):
    """Raised when a save would overwrite a version of the project that someone
    else wrote after we loaded ours (optimistic-concurrency conflict).

    Carries what we loaded (`mine`) and what the server holds now (`theirs`) so
    the UI can say exactly what happened and offer a reload instead of silently
    letting last-write-wins destroy a teammate's ledger edits."""

    def __init__(self, mine, theirs):
        self.mine = mine
        self.theirs = theirs
        super().__init__(
            f"project changed on the server since it was loaded "
            f"(loaded version {mine!r}, server now holds {theirs!r}); "
            f"reload before saving so the newer edits aren't overwritten")


class SupabaseBackend:
    """
    Persists the whole project as a single JSON row in a Supabase (Postgres) table,
    so it survives restarts on ephemeral hosts like Streamlit Cloud.

    Expects a table named `kinematik_project` with columns:
        id   text  (primary key)
        data jsonb
    and these set in the environment / Streamlit secrets:
        SUPABASE_URL, SUPABASE_KEY
    A single row keyed by `project_id` holds the team's data. Concurrency is
    last-write-wins, which is fine for a team of a few editors.

    NOTE on the default row key. It is the literal string "elbee" for one
    reason only: it is the PRIMARY KEY of already-written rows in deployed
    databases. It is never displayed anywhere, and it is not the team name —
    that now comes from the workspace (see _report_org_name in streamlit_app).
    Changing this default would silently point an existing deployment at a
    different, empty row, i.e. look exactly like total data loss to the team
    it happened to. Renaming it is a data migration, not an edit; pass
    `project_id` explicitly for new deployments.

    Multi-tenant deployments do not use this class at all — they go through
    workspace.WorkspaceScopedSupabaseBackend, which keys on workspace_id.
    """

    TABLE = "kinematik_project"

    #: See the class docstring: a legacy row key, never a display name.
    LEGACY_ROW_KEY = "elbee"

    def __init__(self, url: str, key: str, project_id: str = LEGACY_ROW_KEY):
        from supabase import create_client
        self.client = create_client(url, key)
        self.project_id = project_id
        self.url = url
        # Retained so an expired-token error can name the expiry date. Same key
        # the client already holds; keeping a reference widens nothing.
        self.key = key
        self.key_expires_at = _jwt_expiry(key)

    def key_expired(self) -> bool:
        """True if the API key's exp claim is already in the past.

        Checked locally, so the app can warn at startup instead of discovering
        it when someone's first save of the day silently falls back to
        session-only storage.
        """
        import datetime as _dt
        if self.key_expires_at is None:
            return False
        return self.key_expires_at <= _dt.datetime.now(_dt.UTC)

    def key_expires_within(self, days: int = 7) -> bool:
        """True if the key expires soon — worth saying before it bites."""
        import datetime as _dt
        if self.key_expires_at is None:
            return False
        now = _dt.datetime.now(_dt.UTC)
        return now < self.key_expires_at <= now + _dt.timedelta(days=days)

    def read(self) -> dict:
        """Return the whole project blob, using a version-keyed cache so the full
        ~MB document is only transferred over the network when it has actually
        changed.

        Egress note: this document was previously re-fetched in full on every
        Streamlit rerun (each rerun re-runs the script top-to-bottom, and the
        project load sits near the top). On a free-tier plan that repeated
        full-blob transfer is the dominant egress cost. Here we first do the
        cheap scalar version probe (`read_version()`, which transfers only the
        `updated` timestamp), and only pull the full `data` column when the
        version has moved since we last cached it. When nothing changed — the
        common case, since most reruns are a user nudging a slider, not another
        editor saving — we serve the cached blob and transfer only the tiny
        timestamp. Multi-editor correctness is preserved: a write bumps
        `updated`, which changes the cache key, so the next read re-fetches once.

        The cache is process-global (module-level `_project_blob_cache`), so it's
        shared across every browser session on the same Streamlit server, not
        per-session — one editor's save invalidates it for everyone."""
        version = self.read_version()
        cache_key = (self.project_id, version)

        # Cache hit: same project + same version we already hold. version is None
        # only when the probe failed or the row is missing — in that case skip the
        # cache and fall through to an authoritative full read rather than trust a
        # possibly-stale entry.
        if version is not None:
            cached = _project_blob_cache.get(self.project_id)
            if cached is not None and cached[0] == cache_key:
                return cached[1]

        # Cache miss (first load, or the version moved): pull the full blob once.
        resp = (self.client.table(self.TABLE)
                .select("data").eq("id", self.project_id).execute())
        rows = resp.data or []
        blob = rows[0]["data"] if rows else {}

        # Only cache when we have a real version to key on. With version None we
        # can't safely detect the next change, so we don't cache — every such read
        # stays a full authoritative read.
        if version is not None:
            _project_blob_cache[self.project_id] = (cache_key, blob)
        return blob

    def read_version(self):
        """Cheap change-probe for polling: pull ONLY the `updated` timestamp out
        of the JSON row instead of the whole project blob. On Postgres this is a
        tiny scalar select (`data->>'updated'`) rather than transferring the full
        document every poll. Returns None on any error so the caller falls back to
        a full read rather than assuming 'no change'."""
        try:
            resp = (self.client.table(self.TABLE)
                    .select("data->>updated")
                    .eq("id", self.project_id).execute())
            rows = resp.data or []
            if not rows:
                return None
            row = rows[0]
            return row.get("updated") or next(iter(row.values()), None)
        except Exception:
            return None

    def write(self, payload: dict, expected_version=None):
        """Persist the blob with optimistic concurrency.

        expected_version is the `updated` stamp of the blob we LOADED. If the
        row's current stamp differs, someone else saved since we read — raise
        StaleWriteError instead of overwriting their work (the old behaviour
        was unconditional last-write-wins, which silently destroys a
        teammate's edits the moment two people have the app open).

        expected_version=None means "no baseline": first save of a fresh
        project, or a caller that hasn't adopted versioning. If the row does
        not exist we insert; if it exists WITH a version we refuse (someone
        created it while we held an empty project); if it exists without a
        version (a pre-locking legacy blob) we allow the write once, which is
        the upgrade path.
        """
        row = {"id": self.project_id, "data": payload}
        if expected_version is not None:
            # Atomic CAS: UPDATE ... WHERE id = ? AND data->>'updated' = ?.
            # PostgREST returns the updated rows; zero rows = the version moved
            # (or the row vanished) — distinguish and refuse.
            resp = (self.client.table(self.TABLE)
                    .update(row)
                    .eq("id", self.project_id)
                    .eq("data->>updated", str(expected_version))
                    .execute())
            if not (resp.data or []):
                theirs = self.read_version()
                raise StaleWriteError(mine=expected_version, theirs=theirs)
        else:
            current = self.read_version()
            if current is not None:
                # A versioned row exists but we loaded nothing — refuse rather
                # than wipe it. (Legacy unversioned rows return None here and
                # fall through to the upsert, which is the one-time migration.)
                raise StaleWriteError(mine=None, theirs=current)
            self.client.table(self.TABLE).upsert(row).execute()
        # Refresh the process-global cache with what we just wrote, keyed on the
        # payload's own `updated` stamp, so the very next read() on THIS server
        # serves the new blob from memory. Other servers/sessions pick the change
        # up via their own version probe.
        try:
            new_version = payload.get("updated")
            if new_version is not None:
                _project_blob_cache[self.project_id] = (
                    (self.project_id, new_version), payload)
            else:
                _project_blob_cache.pop(self.project_id, None)
        except Exception:
            _project_blob_cache.pop(self.project_id, None)


def _read_credential(name: str):
    """Resolve a credential from either real environment variables or Streamlit
    Cloud secrets. Streamlit secrets (the TOML box in Settings) populate
    `st.secrets`, NOT `os.environ`, so an env-only lookup misses them and the app
    silently falls back to ephemeral local storage. Check both. Importing
    streamlit here (not at module top) keeps this module usable in plain
    scripts/tests with no Streamlit installed.

    In private mode (suspension/private_mode.py) every credential reads as
    absent, so no account backend, sync or analytics service is ever reached."""
    from .private_mode import is_private
    if is_private():
        return None
    val = os.environ.get(name)
    if val:
        return val
    try:
        import streamlit as st
        # st.secrets behaves like a dict; .get avoids raising if the key is absent.
        secret = st.secrets.get(name)
        if secret:
            return str(secret)
    except Exception:
        pass
    return None


def _auto_backend(path: str):
    """
    Choose a backend automatically: Supabase if its credentials are present (in
    the environment or in Streamlit Cloud secrets), otherwise a local JSON file
    (laptop/tests).

    If Supabase credentials ARE set but initialisation fails, we do NOT silently
    fall back — that would drop the team's data into ephemeral storage without
    anyone knowing. Instead we record the error so the app can warn the user, and
    only then fall back. Absence of credentials is the normal local case and is
    silent.
    """
    url = _read_credential("SUPABASE_URL")
    key = _read_credential("SUPABASE_KEY")
    if url and key:
        try:
            return SupabaseBackend(url, key)
        except Exception as e:
            # Credentials were provided but the backend failed — this is worth
            # surfacing, not hiding. Stash the reason on the fallback backend.
            fb = JSONFileBackend(path)
            fb.degraded_reason = (
                "Supabase credentials are set but the connection failed "
                f"({type(e).__name__}: {e}). Falling back to local storage — data "
                "will NOT persist across restarts until this is fixed.")
            return fb
    return JSONFileBackend(path)


# --------------------------------------------------------------------------- #
#  Project store
# --------------------------------------------------------------------------- #
class ProjectStore:
    """
    The team's persistent project memory: weights, decisions, notes.

    Storage is pluggable. By default it reads/writes a local JSON file (great for
    running on a laptop or for tests). If a Supabase backend is configured (via
    environment variables on the deployed app), it persists to a hosted Postgres
    database instead — which survives restarts on ephemeral hosts like Streamlit
    Cloud, where the local filesystem is wiped. The rest of the app doesn't change:
    it calls .load() and .save() the same way regardless of backend.
    """

    # Class-level defaults: guarantee these attributes resolve even if __init__
    # is interrupted partway (a lazy optional-import failure, an exception in
    # load(), or a half-built instance returned from a cache). The render path
    # reads store.geometry / store.board / store.cad_files unconditionally, so a
    # missing attribute turns into a redacted AttributeError on the deployed app.
    geometry = None
    board = None
    cad_files: list = []
    ledger: dict = {}

    def __init__(self, path: str = DEFAULT_PROJECT, backend=None):
        self.path = path
        # No default team name. It used to be one specific team's, which every
        # report then carried until somebody noticed and edited it — and most
        # people don't notice their own team's name being wrong on a document
        # they wrote. Empty means the report headers omit the prefix and the
        # UI shows an empty "Team" box asking to be filled.
        self.team_name = ""
        self.season = str(_dt.date.today().year)
        self.target_mass_kg = 230.0
        self.weights: list[WeightItem] = []
        self.decisions: list[Decision] = []
        self.notes: list[Note] = []
        self.cad_files: list[CADFile] = []
        self.reports: list = []          # stored calculation-report metadata        # Integration ledger (cross-team declarations) — persisted as the raw
        # dict the app keeps in session_state, so this module stays numpy-free
        # and the blob is exactly what the tabs read/write.
        self.ledger: dict = {}
        # Geometric mount-point / keep-out ledger (lazy import to avoid a hard
        # numpy dependency for callers that only touch weights/decisions/notes).
        # Defensive: never let an optional import failure leave the store without
        # the attribute (render_mountpoint_clash reads store.geometry
        # unconditionally — a bare import here turns a missing dep into an
        # AttributeError at `geom = store.geometry`).
        try:
            from .mountpoints import GeometryLedger
            self.geometry = GeometryLedger()
        except Exception:
            self.geometry = None
        # Electronics / PCB ledger (traces, differential pairs, aggressor nets) —
        # the copper-survival + signal-integrity board. Same lazy-import rationale.
        # Defensive: never let an optional import failure leave the store without
        # the attribute (the render path reads store.board unconditionally).
        try:
            from .electronics import BoardLedger
            self.board = BoardLedger()
        except Exception:
            self.board = None
        # Harness ledger (3-D routed wire runs + connectors) — the physical loom
        # in car space: bend radius, strain relief, clearance, and the
        # manufacturing roll-ups (cut length, formboard, BOM, copper mass). Same
        # lazy-import + defensive-default rationale as the board above.
        try:
            from .harness import HarnessLedger
            self.harness = HarnessLedger()
        except Exception:
            self.harness = None
        self.load_error = None
        self.save_error = None
        self.save_hint = None
        self.save_conflict = None       # set when a save loses an optimistic-lock race
        self._loaded_version = None     # `updated` stamp of the blob our edits sit on
        # EV electrical database: pack + motor params extracted from the
        # electrics lead's Excel workbook. Persisted here so teams don't
        # have to re-upload the xlsx every session — configure once, use always.
        self.ev_excel_params: dict = {}
        # Pick a backend: explicit > auto-detected Supabase > local JSON file.
        self.backend = backend or _auto_backend(path)
        self.load()

    def _payload(self) -> dict:
        return {
            "team_name": self.team_name,
            "season": self.season,
            "target_mass_kg": self.target_mass_kg,
            "weights": [asdict(w) for w in self.weights],
            "decisions": [asdict(x) for x in self.decisions],
            "notes": [asdict(n) for n in self.notes],
            "cad_files": [asdict(c) for c in self.cad_files],
            "geometry": self.geometry.as_dict() if self.geometry else {},
            "board": self.board.as_dict() if self.board else {},
            "harness": self.harness.as_dict() if getattr(self, "harness", None) else {},
            "reports": _serialize_reports_safe(getattr(self, "reports", [])),
            "ev_excel_params": getattr(self, "ev_excel_params", {}),
            "ledger": getattr(self, "ledger", {}) or {},
            # The Integration Document ledger — every feature a member has
            # committed, grouped by subsystem. streamlit_app's
            # _persist_doc_ledger() sets this attribute and then calls save();
            # until it was listed here, that attribute went nowhere. save()
            # returned True, _persist_doc_ledger() returned True, and the app
            # told the member "committed to the Integration Document... everyone
            # in the workspace can see it" for a write that never happened. The
            # season-long cross-team deliverable was reset by every restart, and
            # the honest "persisting team-wide failed" branch could never fire
            # because nothing had failed.
            "integration_document": getattr(self, "integration_document", {}) or {},
            "updated": _dt.datetime.now().isoformat(timespec="seconds"),
        }

    def _apply(self, d: dict):
        if not d:
            return
        self.team_name = d.get("team_name", self.team_name)
        self.season = d.get("season", self.season)
        self.target_mass_kg = d.get("target_mass_kg", self.target_mass_kg)
        self.weights = [WeightItem(**w) for w in d.get("weights", [])]
        self.decisions = [Decision(**x) for x in d.get("decisions", [])]
        self.notes = [Note(**n) for n in d.get("notes", [])]
        self.cad_files = [CADFile(**c) for c in d.get("cad_files", [])]
        # KEY-PRESENCE guard, not `.get(k, [])`. An ABSENT key means the payload
        # doesn't carry this field (an older bundle, an external tool); an
        # EMPTY list means there genuinely are none. Collapsing the two is how
        # restoring your own backup used to wipe every stamped report: as_json()
        # had drifted and no longer emitted "reports", so _apply() faithfully
        # set it to []. Newer fields go through this guard for that reason.
        if "reports" in d:
            self.reports = _deserialize_reports_safe(d.get("reports") or [])
        if isinstance(d.get("integration_document"), dict):
            self.integration_document = dict(d["integration_document"])
        geom = d.get("geometry")
        if geom:
            from .mountpoints import GeometryLedger
            self.geometry = GeometryLedger.from_dict(geom)
        board = d.get("board")
        if board:
            from .electronics import BoardLedger
            self.board = BoardLedger.from_dict(board)
        harness = d.get("harness")
        if harness:
            from .harness import HarnessLedger
            self.harness = HarnessLedger.from_dict(harness)
        ev_p = d.get("ev_excel_params")
        if ev_p and isinstance(ev_p, dict):
            self.ev_excel_params = ev_p
        led = d.get("ledger")
        if isinstance(led, dict) and led:
            self.ledger = led

    # ----------------------------- io ---------------------------------- #
    def load(self):
        try:
            d = self.backend.read()
        except FileNotFoundError:
            return  # fresh local project, nothing saved yet — expected
        except Exception as e:
            # A genuine read failure (corrupt file, DB error) shouldn't be hidden.
            self.load_error = f"Could not read saved project data: {e}"
            return
        self._apply(d)
        # Optimistic-concurrency baseline: remember which version of the blob
        # this store's edits are based on. save() sends it as expected_version
        # so a concurrent teammate's save can never be silently overwritten.
        self._loaded_version = (d or {}).get("updated")

    def reload_latest(self):
        """Discard this store's baseline and re-read the server's current blob.
        The recovery path after a StaleWriteError: the user re-applies their
        edit on top of the teammate's version instead of overwriting it."""
        self.save_conflict = None
        self.load()

    def save(self):
        """Persist the project. Fail-safe: a storage backend error (e.g. a remote
        Supabase/Postgres misconfiguration) is recorded on `self.save_error` and
        returns False rather than raising, so a save side-effect can never crash the
        caller. Returns True on success. On the cloud backend, embedded CAD bytes
        are first moved to Storage (offload_cad_files) so the document stays small.

        Concurrency: the write carries the version this store loaded
        (expected_version). If a teammate saved in between, the backend raises
        StaleWriteError; we record it on `self.save_conflict` (and mirror it to
        `save_error` for older call sites) and return False — the caller shows
        the conflict and offers reload_latest(). No silent last-write-wins."""
        try:
            self.offload_cad_files()
        except Exception as e:
            self.cad_offload_error = f"{type(e).__name__}: {e}"
        payload = self._payload()
        try:
            try:
                self.backend.write(
                    payload, expected_version=getattr(self, "_loaded_version", None))
            except TypeError:
                # Backend predates the expected_version contract (external /
                # test doubles) — fall back to the unconditional write.
                self.backend.write(payload)
            self.save_error = None
            self.save_hint = None
            self.save_conflict = None
            # Our write is now the server version; future saves compare to it.
            self._loaded_version = payload.get("updated")
            return True
        except StaleWriteError as e:
            self.save_conflict = str(e)
            self.save_error = (
                "Not saved — a teammate saved a newer version of the project "
                "while you were editing. Reload the latest project, then "
                "re-apply your change so theirs isn't overwritten.")
            return False
        except Exception as e:
            self.save_error = f"Could not write project data: {e}"
            # A cause-specific hint. The previous generic advice named the
            # table, its columns and its RLS policy for every failure, which is
            # the wrong advice for the two most common ones — an expired key and
            # a broken deployment — and sends people auditing policies that
            # were never involved.
            self.save_hint = diagnose_storage_error(
                e, backend=getattr(self, "backend", None))
            return False

    def read_version(self):
        """Cheap 'has anything changed?' probe for the notification poller.

        Delegates to the backend's lightweight version read (file mtime for the
        JSON backend, a scalar `updated` select for Supabase). If the backend
        doesn't implement one, returns None, which callers treat as 'unknown —
        do a full read to be safe'. Never raises."""
        rv = getattr(self.backend, "read_version", None)
        if callable(rv):
            try:
                return rv()
            except Exception:
                return None
        return None

    def as_json(self) -> str:
        """The store as JSON — the SAME shape that gets persisted.

        This used to be a second, hand-maintained field list, and it drifted:
        it never learned about `reports`, `ev_excel_params` or `ledger` after
        those were added to _payload(). Because apply_project_bundle() feeds
        as_json()'s output straight back through _apply(), restoring your own
        backup silently deleted every stamped report. Delegating to _payload()
        means a field added to persistence is in the export by construction.

        `updated` is dropped: it's the optimistic-locking baseline for the
        backend, and carrying a stale one into a restore would confuse the
        concurrency check.
        """
        payload = self._payload()
        payload.pop("updated", None)
        return json.dumps(payload, indent=2)

    # -------------------------- mutations ------------------------------ #
    def add_weight(self, item: WeightItem):
        self.weights.append(item)

    def add_decision(self, dec: Decision):
        self.decisions.append(dec)

    def search_decisions(self, query="", team=None, tag=None, part=None):
        """
        Find decisions by free-text query (matches title + rationale + author + part),
        optional team, tag, and part filters. Returns newest-first. This is the
        'written but findable' layer — the whole point of the handover tool is that
        next year can locate the reasoning in seconds, including by which part it's about.
        """
        q = (query or "").strip().lower()
        out = []
        for d in self.decisions:
            if team and d.team != team:
                continue
            if tag and tag.lower() not in (d.tags or "").lower():
                continue
            if part and part.lower() not in (getattr(d, "part", "") or "").lower():
                continue
            if q:
                haystack = f"{d.title} {d.rationale} {d.author} {d.tags} {getattr(d, 'part', '')}".lower()
                if q not in haystack:
                    continue
            out.append(d)
        return sorted(out, key=lambda d: d.date, reverse=True)

    def all_decision_parts(self):
        """Unique, sorted list of parts/systems referenced across decisions."""
        parts = set()
        for d in self.decisions:
            p = (getattr(d, "part", "") or "").strip()
            if p:
                parts.add(p)
        return sorted(parts)

    def all_decision_tags(self):
        """Unique, sorted list of tags used across decisions (split on commas)."""
        tags = set()
        for d in self.decisions:
            for t in (d.tags or "").split(","):
                t = t.strip()
                if t:
                    tags.add(t)
        return sorted(tags)

    def add_note(self, note: Note):
        self.notes.append(note)

    # ----------------------- CAD library ------------------------------- #
    def add_cad_file(self, cad: CADFile):
        """Publish a file to the shared Team CAD library."""
        self.cad_files.append(cad)

    def remove_cad_file(self, file_id: str) -> bool:
        """Remove a library entry by id. Returns True if one was removed."""
        n0 = len(self.cad_files)
        self.cad_files = [c for c in self.cad_files if c.id != file_id]
        return len(self.cad_files) != n0

    def _cad_bucket(self):
        """The CAD bucket, as the signed-in user (so Storage RLS applies), or None
        when there is no cloud backend."""
        client = getattr(self.backend, "client", None)
        url, key = getattr(client, "supabase_url", None), getattr(client, "supabase_key", None)
        if not (isinstance(url, str) and isinstance(key, str)):
            return None
        token = getattr(getattr(self.backend, "ctx", None), "access_token", None) or key
        try:
            from storage3 import SyncStorageClient
            return SyncStorageClient(url.rstrip("/") + "/storage/v1/",
                                     {"apiKey": key, "Authorization": f"Bearer {token}"}
                                     ).from_(CAD_BUCKET)
        except Exception:
            return None

    def _cad_prefix(self) -> str:
        ctx = getattr(self.backend, "ctx", None)
        tenant = getattr(ctx, "workspace_id", None) or getattr(self.backend, "project_id", "project")
        return _cad_object_name(str(tenant))

    def offload_cad_files(self) -> int:
        """Move embedded CAD bytes into Storage, keeping only the pointer in the
        project document. Returns how many moved; a file whose upload fails stays
        embedded (nothing is lost) and the reason is kept on cad_offload_error."""
        todo = [c for c in getattr(self, "cad_files", None) or []
                if c.kind == "file" and c.data_b64 and not c.storage_path]
        self.cad_offload_error = None
        bucket = self._cad_bucket() if todo else None
        if bucket is None:
            return 0
        import base64
        moved = 0
        for c in todo:
            raw = base64.b64decode(c.data_b64)
            path = f"{self._cad_prefix()}/{c.id}-{_cad_object_name(c.name)}"
            try:
                bucket.upload(path=path, file=raw, file_options={
                    "content-type": "application/octet-stream", "upsert": "true"})
            except Exception as e:
                self.cad_offload_error = f"{type(e).__name__}: {e}"
                continue
            _CAD_BYTES_CACHE[path] = raw
            c.storage_path, c.data_b64 = path, ""
            moved += 1
        return moved

    def cad_bytes(self, cad: CADFile) -> bytes | None:
        """A library file's bytes, wherever they live; None for a link or if the
        bucket can't be read."""
        import base64
        if cad.data_b64:
            return base64.b64decode(cad.data_b64)
        path = cad.storage_path
        if not path:
            return None
        if path not in _CAD_BYTES_CACHE:
            bucket = self._cad_bucket()
            if bucket is None:
                return None
            try:
                data = bucket.download(path)
            except Exception:
                return None
            if len(_CAD_BYTES_CACHE) > 64:
                _CAD_BYTES_CACHE.clear()
            _CAD_BYTES_CACHE[path] = data
        return _CAD_BYTES_CACHE[path]

    def cad_files_for(self, subsystem: str | None = None) -> list[CADFile]:
        """Library entries, newest-first, optionally filtered by subsystem tag
        (case-insensitive). subsystem=None returns everything. Defensive: tolerate
        a store whose cad_files was never initialised (interrupted __init__, old
        cached instance) so the render path can't crash with an AttributeError."""
        out = getattr(self, "cad_files", None) or []
        if subsystem:
            s = subsystem.strip().lower()
            out = [c for c in out if (c.subsystem or "").lower() == s]
        return sorted(out, key=lambda c: c.ts, reverse=True)

    def cad_subsystems(self) -> list[str]:
        """Unique, sorted subsystem tags present in the library."""
        return sorted({(c.subsystem or "general").strip()
                       for c in (getattr(self, "cad_files", None) or [])
                       if (c.subsystem or "").strip()})

    def resolve_note(self, note_id: str):
        for n in self.notes:
            if n.id == note_id:
                n.status = "resolved"

    def reopen_note(self, note_id: str):
        for n in self.notes:
            if n.id == note_id:
                n.status = "open"

    def mark_note_seen(self, viewer: str, exclude_author: bool = True) -> bool:
        """Record that `viewer` has now seen the notes addressed to them.

        Stamps every note this viewer can see (i.e. not ones they authored, when
        exclude_author is set) with a first-seen timestamp. Returns True if any
        note was newly stamped, so the caller knows whether a save is worthwhile.
        A viewer is a stable label — the lead's typed name, or a session id when
        they haven't given one.
        """
        if not viewer:
            return False
        changed = False
        for n in self.notes:
            if exclude_author and n.author and n.author == viewer:
                continue
            if viewer not in n.seen_by:
                n.seen_by[viewer] = _dt.datetime.now().isoformat(timespec="seconds")
                changed = True
        return changed

    def notes_for(self, team: str, include_all=True):
        """Notes addressed to a team (and 'all' broadcasts), newest first."""
        out = [n for n in self.notes
               if n.to_team == team or (include_all and n.to_team == "all")]
        return sorted(out, key=lambda n: n.ts, reverse=True)

    def open_note_count(self, team: str):
        return sum(1 for n in self.notes_for(team) if n.status == "open")

    def remove_weight(self, idx: int):
        if 0 <= idx < len(self.weights):
            self.weights.pop(idx)

    # --------------------- geometry mutations -------------------------- #
    def set_mount_point(self, mp):
        """Add or replace a mount point in the geometry ledger."""
        self.geometry.set_point(mp)

    def set_keepout(self, ko):
        """Add or replace a keep-out volume in the geometry ledger."""
        self.geometry.set_keepout(ko)

    def remove_mount_point(self, name: str):
        self.geometry.points.pop(name, None)

    def remove_keepout(self, name: str):
        self.geometry.keepouts.pop(name, None)

    def move_mount(self, ledger, name: str, xyz_mm, set_by: str = "",
                   update_interface_cg: bool = False):
        """
        Move a mount point and propagate: re-run the clearance clash and re-roll the
        CG through the supplied IntegrationLedger, in one call. Returns the
        PropagationResult. Does NOT auto-save — the caller decides when to persist.
        """
        from .mountpoints import propagate_mount_move
        return propagate_mount_move(
            self.geometry, ledger, name, xyz_mm, set_by=set_by,
            update_interface_cg=update_interface_cg)

    def clash_findings(self):
        """Current clash/clearance findings for the stored geometry."""
        return self.geometry.check_clashes()

    # ---------------------- electronics / PCB board -------------------- #
    def _ensure_board(self):
        """Lazily create the board ledger if an old payload or import gap left it
        unset, so callers can always rely on store.board being present."""
        if getattr(self, "board", None) is None:
            from .electronics import BoardLedger
            self.board = BoardLedger()
        return self.board

    def set_trace(self, tr):
        """Add or replace a copper trace in the board ledger."""
        self._ensure_board().set_trace(tr)

    def set_pair(self, dp):
        """Add or replace a differential pair in the board ledger."""
        self._ensure_board().set_pair(dp)

    def set_aggressor(self, ag):
        """Add or replace an aggressor (noisy) net in the board ledger."""
        self._ensure_board().set_aggressor(ag)

    def remove_trace(self, name: str):
        self._ensure_board().traces.pop(name, None)

    def remove_pair(self, name: str):
        self._ensure_board().pairs.pop(name, None)

    def remove_aggressor(self, name: str):
        self._ensure_board().aggressors.pop(name, None)

    def board_check(self, ledger=None, scenario=None):
        """Run the full pre-fab board gate (copper survival + signal integrity).
        Returns a BoardCheckResult; does NOT auto-save."""
        from .electronics import check_board
        return check_board(self._ensure_board(), ledger=ledger, scenario=scenario)

    # ---------------------- harness / 3-D loom ------------------------- #
    def _ensure_harness(self):
        """Lazily create the harness ledger if an old payload or import gap left
        it unset, so callers can always rely on store.harness being present."""
        if getattr(self, "harness", None) is None:
            from .harness import HarnessLedger
            self.harness = HarnessLedger()
        return self.harness

    def set_wire(self, w):
        """Add or replace a routed wire run in the harness ledger."""
        self._ensure_harness().set_wire(w)

    def set_connector(self, c):
        """Add or replace a connector in the harness ledger."""
        self._ensure_harness().set_connector(c)

    def remove_wire(self, name: str):
        self._ensure_harness().remove_wire(name)

    def remove_connector(self, name: str):
        self._ensure_harness().remove_connector(name)

    def harness_check(self, ledger=None, net_currents=None):
        """Run the full pre-cut harness gate (bend radius + strain relief +
        3-D clearance + ampacity) and roll up cut list / BOM / mass / formboard.

        The keep-outs come from this project's own geometry ledger, so the loom is
        checked against the very volumes the mount-points clash against. Pass the
        integration `ledger` to resolve the installed ambient and each
        conductor's current from the car-level declarations, and `net_currents`
        (from `electronics.net_currents`) so a wire continuing a board net
        inherits the load that net was already sized for. Both are optional —
        without them the ampacity check reports MISSING rather than guessing.

        Returns a HarnessCheckResult; does NOT auto-save."""
        from .harness import check_harness
        keepouts = []
        geom = getattr(self, "geometry", None)
        if geom is not None:
            keepouts = list(getattr(geom, "keepouts", {}).values())
        return check_harness(self._ensure_harness(), keepouts=keepouts,
                             ledger=ledger, net_currents=net_currents)

    # --------------------------- queries ------------------------------- #
    def total_mass_kg(self) -> float:
        return sum(w.total_g for w in self.weights) / 1000.0

    def mass_by_team(self) -> dict:
        out: dict[str, float] = {}
        for w in self.weights:
            out[w.team] = out.get(w.team, 0.0) + w.total_g / 1000.0
        return dict(sorted(out.items(), key=lambda kv: -kv[1]))

    def budget_status(self) -> dict:
        total = self.total_mass_kg()
        over = total - self.target_mass_kg
        return {
            "total_kg": total,
            "target_kg": self.target_mass_kg,
            "delta_kg": over,
            "over_budget": over > 0,
            "pct_of_target": (total / self.target_mass_kg * 100.0)
            if self.target_mass_kg else 0.0,
        }


# --------------------------------------------------------------------------- #
#  CAD mass estimate
# --------------------------------------------------------------------------- #
def estimate_mass_g(volume_mm3: float, material: str) -> float | None:
    rho = MATERIALS.get(material)
    if rho is None or volume_mm3 is None:
        return None
    return (volume_mm3 * 1e-9) * rho * 1000.0   # mm^3 -> m^3 -> kg -> g


# --------------------------------------------------------------------------- #
#  Handover report
# --------------------------------------------------------------------------- #
def build_handover_markdown(store: ProjectStore,
                            geometry: dict | None = None,
                            extra_notes: str = "",
                            frame_tag: str = "") -> str:
    """
    Assemble the full handover report as Markdown. `geometry` is an optional dict
    of the current suspension setup (static alignment, key metrics) so the report
    captures the design state, not just the admin data. `frame_tag` is the team's
    declared coordinate convention (from Frames & Datums) — stamped up front so
    every dimension in this document is unambiguous to next year's cohort.
    """
    b = store.budget_status()
    today = _dt.date.today().isoformat()
    L = []
    _org = " ".join(str(getattr(store, "team_name", "") or "").split())
    L.append(f"# {_org} — Handover Report" if _org else "# Handover Report")
    L.append(f"_Season {store.season} · generated {today}_\n")
    L.append("This report is auto-generated from the KinematiK project file. It "
             "captures the car's design state, weight budget, and the reasoning behind "
             "key decisions so next year's team starts from knowledge, not a blank page.\n")

    # Coordinate convention — first, because every number below assumes it.
    if frame_tag:
        L.append("## Coordinate convention\n")
        L.append(f"> {frame_tag}\n")
        L.append("_All dimensions in this report and in the linked CAD exports "
                 "follow this frame unless a row explicitly states otherwise. "
                 "Declared and maintained in KinematiK → 🧭 Frames & Datums._\n")

    # Weight budget
    L.append("## Weight budget\n")
    status = "OVER BUDGET" if b["over_budget"] else "within budget"
    L.append(f"- Target mass: **{b['target_kg']:.1f} kg**")
    L.append(f"- Current total: **{b['total_kg']:.1f} kg** "
             f"({b['pct_of_target']:.0f}% of target — {status})")
    L.append(f"- Delta: **{b['delta_kg']:+.1f} kg**\n")
    if store.mass_by_team():
        L.append("| Subteam | Mass (kg) |")
        L.append("|---|---|")
        for team, kg in store.mass_by_team().items():
            L.append(f"| {team} | {kg:.2f} |")
        L.append("")
    if store.weights:
        L.append("### Logged parts\n")
        L.append("| Team | Part | Qty | Mass each (g) | Total (g) | Source |")
        L.append("|---|---|---|---|---|---|")
        for w in store.weights:
            L.append(f"| {w.team} | {w.name} | {w.qty} | {w.mass_g:.0f} | "
                     f"{w.total_g:.0f} | {w.source} |")
        L.append("")

    # Suspension / geometry state
    if geometry:
        L.append("## Suspension design state\n")
        for k, v in geometry.items():
            # None means the caller could not read this value (unconverged
            # solve, exotic topology, a module another tab shadowed). It is NOT
            # zero. The caller used to coerce every failure to 0.0, so a report
            # handed to next year's team could state "scrub_radius_mm: 0.00" —
            # a plausible, checkable-looking number that nobody measured. Say
            # so instead; an admitted gap costs an hour, a fabricated zero can
            # cost a season.
            if v is None:
                L.append(f"- {k}: _not available — re-export with a converged "
                         f"solve to capture this_")
            elif isinstance(v, float):
                L.append(f"- {k}: {v:.2f}")
            else:
                L.append(f"- {k}: {v}")
        L.append("")

    # Stamped reports — produced by the report store, and until now read by
    # nobody. A signed-off calculation report with a content hash is the single
    # most valuable artifact this tool makes for next year, and the handover
    # document existed without mentioning that any had been written.
    _reports = getattr(store, "reports", None) or []
    if _reports:
        L.append("## Signed-off calculation reports\n")
        L.append("_Stamped in KinematiK. The content hash identifies the exact "
                 "inputs each conclusion was drawn from._\n")
        L.append("| Report | Team | Part | Date | Signed off | Hash |")
        L.append("|---|---|---|---|---|---|")
        for r in _reports:
            _h = str(getattr(r, "content_hash", "") or "")[:12]
            _sig = "yes" if getattr(r, "signed_off", False) else "—"
            L.append(f"| {getattr(r, 'title', '')} | {getattr(r, 'team', '')} "
                     f"| {getattr(r, 'part', '')} | {getattr(r, 'date', '')} "
                     f"| {_sig} | `{_h}` |")
        L.append("")

    # Integration Document — which subsystems have committed their work.
    _idoc = getattr(store, "integration_document", None) or {}
    if _idoc:
        L.append("## Integration Document coverage\n")
        L.append("_Features committed to the team-wide Integration Document. "
                 "Open the Integration tab in KinematiK for the full combined "
                 "deliverable._\n")
        L.append("| Feature | Subsystem | Committed |")
        L.append("|---|---|---|")
        for _k in sorted(_idoc):
            _e = _idoc.get(_k) or {}
            L.append(f"| {_e.get('label', _k)} | {_e.get('subsystem', '—')} "
                     f"| {_e.get('committed_on', '—')} |")
        L.append("")

    # Decision log
    L.append("## Design decisions & rationale\n")
    if not store.decisions:
        L.append("_No decisions logged yet. Log them as you go — this is the section "
                 "next year's team will thank you for._\n")
    else:
        for d in sorted(store.decisions, key=lambda x: x.date):
            head = f"### {d.title}  \n"
            meta = f"_{d.team} · {d.date}"
            if d.author:
                meta += f" · {d.author}"
            if d.tags:
                meta += f" · {d.tags}"
            meta += "_\n"
            L.append(head + meta)
            L.append(d.rationale + "\n")

    if extra_notes.strip():
        L.append("## Additional notes\n")
        L.append(extra_notes.strip() + "\n")

    # Open cross-team items — unresolved interfaces next year must not lose
    open_notes = [n for n in store.notes if n.status == "open"]
    if open_notes:
        L.append("## Open cross-team items\n")
        L.append("_Unresolved interface notes carried into handover — these are loose "
                 "ends the next team needs to close._\n")
        L.append("| From | To | Note | Urgent |")
        L.append("|---|---|---|---|")
        for n in sorted(open_notes, key=lambda x: x.ts):
            u = "yes" if n.urgent else ""
            msg = n.message.replace("|", "/")
            L.append(f"| {n.from_team} | {n.to_team} | {msg} | {u} |")
        L.append("")

    L.append("---")
    L.append("_Generated by KinematiK · open-source FSAE suspension & integration tool._")
    return "\n".join(L)


#: Markdown image lines whose target uses this scheme are report FIGURES: the
#: charts the app captured while the member worked. They are resolved from the
#: ``figures`` mapping handed to :func:`render_pdf` rather than from disk, so
#: the Markdown stays a plain portable string (it is also offered as a .md
#: download, and persisted into the Integration Ledger) while the PDF still
#: gets real pixels.
FIGURE_SCHEME = "kinematik-fig:"

#: Codepoints above the BMP are pictographic emoji (📐 📈 📋 ⬇ …). ReportLab's
#: built-in Type-1 fonts have no glyph for them and neither does any TTF we can
#: rely on shipping, so they render as a black tofu box — which is what the "■"
#: at the start of every heading in the old reports actually was. The app's
#: on-screen labels are full of them and should stay that way; they are stripped
#: HERE, at the PDF boundary, and nowhere else.
#:
#: BMP symbols (✓ ✗ ⚠ ° · —) are deliberately NOT stripped: DejaVu covers them,
#: and they carry the verdict marks the report exists to communicate.
_EMOJI_RE = None
_FONT_STATE = None              # cached (regular, bold) face names
_FONT_COVERAGE = None           # cached set of codepoints the font can draw


def _font_coverage():
    """Codepoints the registered PDF font can actually draw, or None.

    Ground truth beats guessing. The previous approach enumerated Unicode
    ranges that "look like emoji", which is a moving target: it correctly
    dropped 📐 and 📈 but let ⛓ (U+26D3, Fusebox) through to render as a tofu
    box, because U+26D3 sits in a block that also contains ⚠ and ℹ — symbols
    the font DOES have and the report needs. Asking the font which characters
    it owns cannot drift when someone picks a new tab icon.

    Intersects regular and bold: headings are bold, and the bold face carries
    ~20 fewer glyphs, so a character present only in regular would still tofu
    in every heading.
    """
    global _FONT_COVERAGE
    if _FONT_COVERAGE is not None:
        return _FONT_COVERAGE or None
    _FONT_COVERAGE = set()
    try:
        from reportlab.pdfbase import pdfmetrics as _pm
        faces = []
        for name in _register_report_font():
            f = _pm.getFont(name).face
            cmap = getattr(f, "charToGlyph", None)
            if cmap:
                faces.append(set(cmap))
        if faces:
            _FONT_COVERAGE = set.intersection(*faces)
    except Exception:
        _FONT_COVERAGE = set()
    return _FONT_COVERAGE or None

#: Emoji that carry MEANING in a report get folded to a text-presentation
#: equivalent instead of being deleted. ✅ (U+2705) and ❌ (U+274C) are
#: emoji-only codepoints that no embeddable text font covers, but they are the
#: pass/fail marks on every captured verdict — dropping them would turn "✅
#: bump steer in band" and "❌ bump steer out of band" into the same sentence.
#: Their dingbat cousins ✓ and ✗ ARE in DejaVu and say the same thing.
_GLYPH_FALLBACKS = {
    "\u2705": "\u2713",         # ✅ -> ✓
    "\u274c": "\u2717",         # ❌ -> ✗
    "\u26d4": "\u2717",         # ⛔ -> ✗
    "\U0001f6d1": "\u2717",     # 🛑 -> ✗
    "\u2757": "!",              # ❗
    "\u2049": "!?",             # ⁉
}


def _register_report_font():
    """Register a Unicode TTF with ReportLab; return (regular, bold) face names.

    Falls back to Helvetica when no suitable TTF is on the box, in which case
    the PDF still builds — degree signs and check marks just lose fidelity.
    DejaVu is tried first because matplotlib bundles it, and matplotlib is
    already a dependency for rendering the report's figures, so on any install
    that can draw a chart this font is guaranteed to be present.
    """
    global _FONT_STATE
    if _FONT_STATE is not None:
        return _FONT_STATE
    _FONT_STATE = ("Helvetica", "Helvetica-Bold")
    try:
        import os as _os
        from reportlab.pdfbase import pdfmetrics as _pm
        from reportlab.pdfbase.ttfonts import TTFont as _TTF

        candidates = []
        try:
            import matplotlib as _mpl
            _fd = _os.path.join(_os.path.dirname(_mpl.__file__),
                                "mpl-data", "fonts", "ttf")
            candidates.append((_os.path.join(_fd, "DejaVuSans.ttf"),
                               _os.path.join(_fd, "DejaVuSans-Bold.ttf")))
        except Exception:
            pass
        candidates += [
            ("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
             "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"),
            ("/Library/Fonts/Arial Unicode.ttf",
             "/Library/Fonts/Arial Unicode.ttf"),
        ]
        for reg, bold in candidates:
            if not (_os.path.exists(reg) and _os.path.exists(bold)):
                continue
            _pm.registerFont(_TTF("KinematiK", reg))
            _pm.registerFont(_TTF("KinematiK-Bold", bold))
            from reportlab.lib.fonts import addMapping as _map
            _map("KinematiK", 0, 0, "KinematiK")
            _map("KinematiK", 1, 0, "KinematiK-Bold")
            _map("KinematiK", 0, 1, "KinematiK")
            _map("KinematiK", 1, 1, "KinematiK-Bold")
            _FONT_STATE = ("KinematiK", "KinematiK-Bold")
            break
    except Exception:
        pass
    return _FONT_STATE


def strip_unprintable(text):
    """Make a line safe for the PDF fonts: fold meaningful emoji to text
    equivalents, drop anything the font cannot draw, tidy the leftover space."""
    global _EMOJI_RE
    import re as _re
    out = text or ""
    for src, dst in _GLYPH_FALLBACKS.items():
        if src in out:
            out = out.replace(src, dst)
    # Variation selectors and ZWJ are formatting, not characters. Some fonts
    # list them in their cmap, so the coverage filter below would keep them —
    # leaving an invisible codepoint where a stripped emoji used to be (⛓️
    # Fusebox became " Fusebox", with a leading ghost). Drop them always.
    out = out.replace("\ufe0f", "").replace("\ufe0e", "").replace("\u200d", "")

    cov = _font_coverage()
    if cov is not None:
        # Ground truth: keep ASCII and whatever the embedded font owns.
        out = "".join(c for c in out if ord(c) < 128 or ord(c) in cov)
    else:
        # No TTF registered (built-in Helvetica) — fall back to dropping the
        # ranges that are pictographic emoji by construction.
        if _EMOJI_RE is None:
            _EMOJI_RE = _re.compile(
                "[\U0001F000-\U0001FAFF"
                "\u2190-\u21FF\u2B00-\u2BFF\u2700-\u2710\uFE0F\u200D]")
        out = _EMOJI_RE.sub("", out)
    return _re.sub(r"[ \t]{2,}", " ", out).strip()


def render_pdf(markdown_text: str, out_path: str, figures=None):
    """Render the handover Markdown to a clean PDF via reportlab.

    ``figures`` is an optional ``{ref: png_bytes}`` mapping. A Markdown line of
    the form ``![Caption](kinematik-fig:REF)`` is replaced by the PNG for REF,
    scaled to the text column and captioned. A ref with no bytes degrades to an
    italic note naming the figure — never to silence, and never to a broken
    image box, because a design-review reader has to be able to tell "this
    chart was not exported" from "this chart does not exist".

    The parameter is optional and keyword-friendly, so every existing
    ``render_pdf(md, path)`` call keeps working unchanged.
    """
    import re as _re
    from reportlab.lib.pagesizes import A4
    from reportlab.lib.styles import getSampleStyleSheet, ParagraphStyle
    from reportlab.lib.units import mm
    from reportlab.lib import colors
    from reportlab.lib.utils import ImageReader
    from reportlab.platypus import (SimpleDocTemplate, Paragraph, Spacer,
                                    Table, TableStyle, Image, KeepTogether)

    figures = figures or {}
    fig_re = _re.compile(r'^!\[(?P<alt>.*?)\]\('
                         + _re.escape(FIGURE_SCHEME)
                         + r'(?P<ref>[^)]+)\)\s*$')

    base_font, bold_font = _register_report_font()

    # Usable text column: A4 width less the 18 mm margins set on the doc below.
    _frame_w = A4[0] - 36 * mm

    styles = getSampleStyleSheet()
    h1 = ParagraphStyle("h1", parent=styles["Heading1"], fontSize=18, spaceAfter=8,
                        fontName=bold_font)
    h2 = ParagraphStyle("h2", parent=styles["Heading2"], fontSize=13,
                        textColor=colors.HexColor("#0f6e56"), spaceBefore=10,
                        spaceAfter=4, fontName=bold_font)
    h3 = ParagraphStyle("h3", parent=styles["Heading3"], fontSize=11,
                        spaceBefore=6, fontName=bold_font)
    body = ParagraphStyle("body", parent=styles["BodyText"], fontSize=9.5,
                          leading=13, fontName=base_font)
    cell = ParagraphStyle("cell", parent=body, fontSize=8, leading=10.5,
                          spaceBefore=0, spaceAfter=0)
    cell_head = ParagraphStyle("cellhead", parent=cell, fontName=bold_font)
    caption = ParagraphStyle("caption", parent=body, fontSize=8.5, leading=11,
                             alignment=1,          # centred under the figure
                             textColor=colors.HexColor("#4a5560"),
                             spaceBefore=2, spaceAfter=8)
    missing = ParagraphStyle("missing", parent=body, fontSize=9,
                             textColor=colors.HexColor("#8a6d1f"))

    flow = []
    table_buf = []

    def _figure_flowables(alt, ref):
        """Image + caption for one captured chart, or an honest stand-in."""
        png = figures.get(ref)
        label = alt or ref
        if not png and label.startswith("(untitled chart)"):
            # A chart with no title, no labelled axes and no picture tells a reader nothing; "[figure not
            # exported: (untitled chart) — 121 series]" reached a team's PDF from a 3-D view nobody had asked
            # for. A named chart that cannot be drawn still gets its honest stand-in below.
            return []
        if not png:
            return [Paragraph(
                _md_to_rl(f"[figure not exported: {label}]"), missing),
                Spacer(1, 4)]
        try:
            import io as _io
            reader = ImageReader(_io.BytesIO(png))
            iw, ih = reader.getSize()
            if not iw or not ih:
                raise ValueError("zero-sized image")
            # Fit the text column, and cap the height so one tall chart cannot
            # push the rest of a section onto its own page.
            draw_w = min(float(_frame_w), float(iw))
            draw_h = draw_w * (float(ih) / float(iw))
            max_h = 105 * mm
            if draw_h > max_h:
                draw_h = max_h
                draw_w = draw_h * (float(iw) / float(ih))
            img = Image(_io.BytesIO(png), width=draw_w, height=draw_h)
            img.hAlign = "CENTER"
            # KeepTogether so a caption never orphans onto the following page.
            return [KeepTogether([img, Paragraph(_md_to_rl(label), caption)])]
        except Exception as exc:
            return [Paragraph(
                _md_to_rl(f"[figure could not be embedded: {label} "
                          f"— {type(exc).__name__}]"), missing),
                Spacer(1, 4)]

    def _md_to_rl(text: str) -> str:
        """Convert a single line of Markdown inline syntax to ReportLab XML.

        Safe order of operations:
          1. Escape bare & so it doesn't conflict with XML entities.
          2. Escape bare < and > that are NOT part of our own tags, so
             filenames like .kicad_pcb and angle-bracket expressions don't
             inject broken XML into the Paragraph parser.
          3. Apply **bold** and _italic_ using word-boundary-aware regexes
             so underscores INSIDE words (e.g. kicad_pcb, file_name) are
             never mistaken for italic markers.
        """
        # 0. Drop emoji no PDF font can draw, before anything else measures the
        #    string — otherwise every heading opens with a tofu box.
        text = strip_unprintable(text)
        # 1. Escape & first (must come before we introduce any & via entities)
        text = text.replace("&", "&amp;")
        # 2. Escape bare < and > (ReportLab's Paragraph parser chokes on them)
        text = text.replace("<", "&lt;").replace(">", "&gt;")
        # 3. Bold: **text** — greedy enough for multi-word spans
        text = _re.sub(r'\*\*(.+?)\*\*', r'<b>\1</b>', text)
        # 4. Italic: _text_ only when the underscores sit at word boundaries,
        #    i.e. NOT preceded/followed by a word character.  This skips
        #    snake_case identifiers and file extensions like .kicad_pcb.
        text = _re.sub(r'(?<!\w)_([^_]+?)_(?!\w)', r'<i>\1</i>', text)
        return text

    def flush_table():
        nonlocal table_buf
        if not table_buf:
            return
        raw = [[c.strip() for c in r.strip().strip("|").split("|")]
               for r in table_buf if "---" not in r]
        # Cells go through the SAME inline-Markdown conversion as body text and
        # become Paragraphs. Previously they were passed to Table as bare
        # strings, so a cell reading "**-1.50 °**" printed its asterisks and a
        # long cell ran off the page instead of wrapping. That was invisible
        # while the reports only contained bullet lists; the results table puts
        # bold values in every row.
        rows = [[Paragraph(_md_to_rl(c), cell_head if i == 0 else cell)
                 for c in r] for i, r in enumerate(raw)]
        if rows:
            ncols = max(len(r) for r in rows)
            for r in rows:                      # pad ragged rows
                r.extend(Paragraph("", cell) for _ in range(ncols - len(r)))
            # Size columns to their CONTENT, not equally. Equal widths gave a
            # 7-column CAN table 78 pt per column, so "coolant_temp_in" broke
            # mid-word while the DLC column sat almost empty beside it.
            #
            # Padding is allocated FIRST, as a flat per-column constant, and
            # only the remainder is split proportionally. Distributing the full
            # frame proportionally looks right and isn't: reportlab's cell
            # padding is a fixed cost per column, so it eats a trivial slice of
            # a wide column and most of a narrow one — which is how a 39 pt "ID"
            # column still wrapped "0x400" onto two lines.
            # Padding is a fixed per-column cost, so a wide table has to buy
            # it back before anything is left to print in. At 10 columns the
            # old flat 3 pt per side spent 60 pt of the frame on padding and
            # then scaled every column down to fit, which drove the narrow
            # ones BELOW their own padding: reportlab then reports a negative
            # availWidth and refuses to build the document at all. Padding now
            # shrinks with the column count, and no column is ever scaled
            # below the width its own padding needs plus one character.
            _PAD = 3.0 if ncols <= 6 else (2.0 if ncols <= 9 else 1.0)
            _MIN_TEXT = 6.0                    # pt of printable width, minimum
            overhead = 2 * _PAD * ncols
            widths = []
            for c in range(ncols):
                longest = 1
                for r in raw:
                    if c < len(r):
                        longest = max(longest, len(r[c]))
                widths.append(min(longest, 40))
            total = float(sum(widths)) or 1.0
            avail = max(_frame_w - overhead, _frame_w * 0.5)
            # ~4.6 pt per character at 8 pt in a proportional face, so a column
            # never gets less room than its own longest word needs.
            colw = [2 * _PAD + max(w * 4.6, avail * w / total) for w in widths]
            # Per-column floor: the column's longest single word, so a number or a unit is never broken across
            # lines ("3.656" printed as "3.65" over "6" reads as two values). Capped so one long token cannot
            # starve the rest of the table.
            words = [max([len(tok) for r in raw if c < len(r) for tok in str(r[c]).split()] or [1])
                     for c in range(ncols)]
            floors = [2 * _PAD + max(_MIN_TEXT, min(wd, 18) * 4.6) for wd in words]
            floor = 2 * _PAD + _MIN_TEXT
            if sum(floors) <= _frame_w:
                colw = [max(w, f) for w, f in zip(colw, floors)]
                for _ in range(12):
                    excess = sum(colw) - _frame_w
                    if excess <= 1e-6:
                        break
                    slack = sum(w - f for w, f in zip(colw, floors) if w > f)
                    if slack <= 1e-6:
                        break
                    take = min(1.0, excess / slack)
                    colw = [w - (w - f) * take if w > f else w for w, f in zip(colw, floors)]
            elif floor * ncols > _frame_w:
                # More columns than the page can hold even at one character
                # each. Give every column an equal slice and let the cells
                # wrap; a cramped table still beats no document.
                colw = [_frame_w / ncols] * ncols
            else:
                # Shrink only the columns that have slack, so the scaling can
                # never push a column under its floor. Repeat until the total
                # fits or nothing is left to take.
                for _ in range(8):
                    excess = sum(colw) - _frame_w
                    if excess <= 1e-6:
                        break
                    slack = sum(w - floor for w in colw if w > floor)
                    if slack <= 1e-6:
                        colw = [_frame_w / ncols] * ncols
                        break
                    take = min(1.0, excess / slack)
                    colw = [w - (w - floor) * take if w > floor else w
                            for w in colw]
            t = Table(rows, hAlign="LEFT", colWidths=colw)
            t.setStyle(TableStyle([
                ("FONTSIZE", (0, 0), (-1, -1), 8),
                ("VALIGN", (0, 0), (-1, -1), "MIDDLE"),
                ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor("#e1f5ee")),
                ("GRID", (0, 0), (-1, -1), 0.4, colors.HexColor("#cccccc")),
                ("ROWBACKGROUNDS", (0, 1), (-1, -1),
                 [colors.white, colors.HexColor("#f6f6f6")]),
                ("TOPPADDING", (0, 0), (-1, -1), 3),
                ("BOTTOMPADDING", (0, 0), (-1, -1), 3),
                # Must match _PAD in the width calculation above, or narrow
                # columns wrap despite the arithmetic saying they fit — and a
                # column narrower than its padding makes reportlab refuse the
                # whole document, so this tracks _PAD rather than hard-coding.
                ("LEFTPADDING", (0, 0), (-1, -1), _PAD),
                ("RIGHTPADDING", (0, 0), (-1, -1), _PAD),
            ]))
            flow.append(t)
            flow.append(Spacer(1, 6))
        table_buf = []

    for line in markdown_text.splitlines():
        s = line.rstrip()
        if s.startswith("|"):
            table_buf.append(s)
            continue
        flush_table()
        _fig = fig_re.match(s.strip()) if s.startswith("![") else None
        if _fig:
            flow.extend(_figure_flowables(_fig.group("alt"),
                                          _fig.group("ref")))
        elif not s:
            flow.append(Spacer(1, 4))
        elif s.startswith("# "):
            flow.append(Paragraph(_md_to_rl(s[2:]), h1))
        elif s.startswith("## "):
            flow.append(Paragraph(_md_to_rl(s[3:]), h2))
        elif s.startswith("### "):
            flow.append(Paragraph(_md_to_rl(s[4:].replace("  ", "")), h3))
        elif s.startswith("- "):
            flow.append(Paragraph("• " + _md_to_rl(s[2:]), body))
        elif s.startswith("---"):
            flow.append(Spacer(1, 6))
        else:
            flow.append(Paragraph(_md_to_rl(s), body))
    flush_table()

    doc = SimpleDocTemplate(out_path, pagesize=A4,
                            topMargin=18 * mm, bottomMargin=18 * mm,
                            leftMargin=18 * mm, rightMargin=18 * mm)
    doc.build(flow)
    return out_path
