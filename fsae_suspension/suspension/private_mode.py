"""Private mode: run KinematiK on your own computer with nothing sent anywhere.

``kinematik-local`` starts the app with ``KINEMATIK_PRIVATE=1``. In that mode:

* the app's Python process refuses every network connection, and every name
  lookup, that is not for this computer (``install_network_guard``), so a code
  path that would reach the internet fails instead of sending anything. Proxy
  settings are cleared too: a proxy running on this computer would otherwise be
  a local connection that forwards everything out;
* no account backend and no usage analytics: credentials read as absent and
  analytics are off, so projects are kept in a local file;
* the page loads no web fonts or scripts from other sites, and chart downloads
  carry their plotting library inline;
* Streamlit's own usage statistics are off and the server listens on this
  computer only, so nobody else on the network can open it.

The guard covers the Python side. The browser only talks to the local server.
"""
from __future__ import annotations

import argparse
import ipaddress
import os
import socket
import subprocess  # nosec B404  # runs `python -m streamlit` with a fixed argument list, no shell
import sys
from pathlib import Path

ENV = "KINEMATIK_PRIVATE"

NOTE = ("Private mode: KinematiK is running only on this computer. "
        "Nothing you enter or upload is sent anywhere.")

#: Streamlit settings for a private session. Command-line flags override the
#: repository's .streamlit/config.toml, which is tuned for tunnel sharing.
STREAMLIT_FLAGS = (
    "--server.address", "127.0.0.1",
    "--browser.serverAddress", "localhost",
    "--browser.gatherUsageStats", "false",
    "--server.enableCORS", "true",
    "--server.enableXsrfProtection", "true",
)


class PrivateModeBlocked(OSError):
    """Raised when code tries to reach another computer in private mode."""


def is_private(environ=None) -> bool:
    """True when the app runs in private mode (``KINEMATIK_PRIVATE=1``)."""
    value = (os.environ if environ is None else environ).get(ENV)
    return value is not None and value.strip().lower() in ("1", "true", "yes", "on")


def is_local_host(host) -> bool:
    """True when ``host`` names this computer: a loopback address or localhost."""
    if host is None:
        return False
    if isinstance(host, bytes):
        host = host.decode("ascii", "replace")  # pragma: no mutate (codec names compare case-blind)
    name = str(host).strip().strip("[]").lower()
    if name == "localhost" or name.endswith(".localhost"):
        return True
    try:
        addr = ipaddress.ip_address(name)          # takes an IPv6 scope such as ::1%lo0
    except ValueError:
        return False
    # Python 3.12 does not count ::ffff:127.0.0.1 as loopback; 3.13 does, so there the next line cannot be told apart.
    mapped = getattr(addr, "ipv4_mapped", None)  # pragma: no mutate (redundant on Python 3.13)
    return bool(addr.is_loopback or (mapped is not None and mapped.is_loopback))


def _address_is_local(address) -> bool:
    if isinstance(address, (str, bytes)):
        return True                      # a Unix socket path stays on this computer
    if isinstance(address, tuple) and address:
        return is_local_host(address[0])
    return False


def _blocked(what) -> PrivateModeBlocked:
    return PrivateModeBlocked(
        f"Private mode blocked a connection to {what!r}: KinematiK is set to keep "
        "everything on this computer.")


#: The unguarded socket functions. Kept on the socket module itself so the
#: guard survives the app re-importing this package after a code update
#: instead of wrapping itself a second time.
_ORIGINAL = socket.__dict__.setdefault("_kinematik_unguarded", {})

def _is_proxy_var(name: str) -> bool:
    """Python's HTTP libraries take any variable named ``*_proxy`` (any case) as a proxy, except ``no_proxy``."""
    low = name.lower()
    return low.endswith("_proxy") and low != "no_proxy"


def install_network_guard(environ=None) -> bool:
    """In private mode, refuse connections and name lookups for other computers.

    Returns True when the guard is in place (installed now or before), False
    outside private mode. Safe to call on every rerun.
    """
    if not is_private(environ):
        return False
    if _ORIGINAL:
        return True
    _ORIGINAL["proxies"] = {v: os.environ.pop(v) for v in list(os.environ) if _is_proxy_var(v)}
    _ORIGINAL.update(
        connect=socket.socket.connect,
        connect_ex=socket.socket.connect_ex,
        getaddrinfo=socket.getaddrinfo,
        create_connection=socket.create_connection,
    )

    def connect(sock, address):
        if not _address_is_local(address):
            raise _blocked(address)
        return _ORIGINAL["connect"](sock, address)

    def connect_ex(sock, address):
        if not _address_is_local(address):
            raise _blocked(address)
        return _ORIGINAL["connect_ex"](sock, address)

    def getaddrinfo(host, *args, **kwargs):
        if host is not None and not is_local_host(host):     # None: a passive lookup for this computer
            raise _blocked(host)
        return _ORIGINAL["getaddrinfo"](host, *args, **kwargs)

    def create_connection(address, *args, **kwargs):
        if not _address_is_local(address):
            raise _blocked(address)
        return _ORIGINAL["create_connection"](address, *args, **kwargs)

    socket.socket.connect = connect
    socket.socket.connect_ex = connect_ex
    socket.getaddrinfo = getaddrinfo
    socket.create_connection = create_connection
    return True


def remove_network_guard() -> None:
    """Undo ``install_network_guard`` (used by the tests)."""
    if not _ORIGINAL:
        return
    socket.socket.connect = _ORIGINAL["connect"]
    socket.socket.connect_ex = _ORIGINAL["connect_ex"]
    socket.getaddrinfo = _ORIGINAL["getaddrinfo"]
    socket.create_connection = _ORIGINAL["create_connection"]
    os.environ.update(_ORIGINAL["proxies"])
    _ORIGINAL.clear()


def plotly_js_mode(environ=None):
    """How a downloaded chart carries plotly.js: inline in private mode, else from the CDN."""
    return True if is_private(environ) else "cdn"


def app_path() -> Path:
    """The app's entry file, next to the ``suspension`` package in a clone."""
    return Path(__file__).resolve().parent.parent / "streamlit_app.py"


def build_command(app: Path, port=None, open_browser: bool = True) -> list:
    """The ``python -m streamlit run`` command for a private session."""
    cmd = [sys.executable, "-m", "streamlit", "run", str(app), *STREAMLIT_FLAGS,
           "--server.headless", "false" if open_browser else "true"]
    if port is not None:
        cmd += ["--server.port", str(int(port))]
    return cmd


def main(argv=None) -> int:
    """``kinematik-local``: start the app privately; returns the process exit code."""
    ap = argparse.ArgumentParser(prog="kinematik-local", description=NOTE)
    ap.add_argument("--port", type=int, help="port to serve on (default 8501)")  # pragma: no mutate (help text)
    ap.add_argument("--no-browser", action="store_true", help="do not open a browser tab")  # pragma: no mutate (help text)
    ap.add_argument("--print", dest="print_only", action="store_true", help="show the command only")  # pragma: no mutate (help text)
    args = ap.parse_args(argv)
    app = app_path()
    if not app.is_file():
        print("kinematik-local runs from a clone of the repository:\n"
              "  git clone https://github.com/frederikexd/kinematik.git\n"
              "  cd kinematik/fsae_suspension && pip install -r requirements.txt -e . && kinematik-local",
              file=sys.stderr)
        return 2
    cmd = build_command(app, args.port, open_browser=not args.no_browser)
    if args.print_only:
        print(" ".join(cmd))
        return 0
    print(NOTE)
    env = {k: v for k, v in os.environ.items() if not _is_proxy_var(k)}
    env[ENV] = "1"
    return subprocess.call(cmd, cwd=str(app.parent), env=env)  # fixed argument list, no shell


if __name__ == "__main__":
    raise SystemExit(main())
