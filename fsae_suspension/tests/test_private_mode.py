"""Private mode (`kinematik-local`): nothing leaves the computer.

The claim in README.md and PRIVACY.md is only as good as these checks: the guard refuses outside connections and name
lookups but lets the local server work, credentials and analytics are off, the page carries no third-party fonts, and
the whole app runs with the guard on without trying to reach anything.
"""
import os
import socket
import subprocess
import threading
import urllib.error
import urllib.request

import pytest

from suspension import private_mode as pm

APP = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "streamlit_app.py")


#  The socket functions as Python ships them, so every test that installs the guard can check it comes off cleanly.
REAL = (socket.socket.connect, socket.socket.connect_ex, socket.getaddrinfo, socket.create_connection)


@pytest.fixture
def private(monkeypatch):
    monkeypatch.setenv(pm.ENV, "1")
    monkeypatch.setenv("HTTPS_PROXY", "http://127.0.0.1:9")      # set here, so the checks hold on any machine
    yield
    pm.remove_network_guard()
    assert (socket.socket.connect, socket.socket.connect_ex, socket.getaddrinfo, socket.create_connection) == REAL
    assert os.environ.get("HTTPS_PROXY") == "http://127.0.0.1:9"


@pytest.fixture
def attempts(monkeypatch):
    """Every outside address the guard refused during the test."""
    seen = []
    real = pm._blocked

    def spy(what):
        seen.append(what)
        return real(what)
    monkeypatch.setattr(pm, "_blocked", spy)
    return seen


@pytest.mark.parametrize("value,expected", [
    ("1", True), ("true", True), ("ON", True), (" yes ", True),
    ("0", False), ("", False), ("off", False), ("private", False)])
def test_private_mode_is_read_from_the_environment(value, expected):
    assert pm.is_private({pm.ENV: value}) is expected
    assert pm.is_private({}) is False


@pytest.mark.parametrize("host", ["localhost", "LOCALHOST", "app.localhost", "127.0.0.1", "127.8.9.1", "::1",
                                  "[::1]", "::ffff:127.0.0.1", b"127.0.0.1", "::1%lo0"])
def test_this_computer_counts_as_local(host):
    assert pm.is_local_host(host)


@pytest.mark.parametrize("host", ["example.com", "fonts.googleapis.com", "8.8.8.8", "10.0.0.5", "192.168.1.20",
                                  "::ffff:8.8.8.8", "localhost.example.com", "Xlocalhost", b"\xfflocalhost", "", None])
def test_other_computers_do_not(host):
    assert not pm.is_local_host(host)


def test_what_counts_as_a_proxy_setting():
    for name in ("https_proxy", "HTTP_PROXY", "all_proxy", "DOCKER_HTTPS_PROXY", "npm_config_https_proxy"):
        assert pm._is_proxy_var(name)
    for name in ("no_proxy", "NO_PROXY", "proxy", "PROXY_PORT", "KINEMATIK_PRIVATE"):
        assert not pm._is_proxy_var(name)


def test_only_tuples_of_this_computer_and_socket_paths_are_local_addresses():
    assert pm._address_is_local(("127.0.0.1", 80)) and pm._address_is_local("/tmp/app.sock")
    assert pm._address_is_local(b"/tmp/app.sock")
    for address in (("8.8.8.8", 53), (), ["127.0.0.1", 80], None, 8501):
        assert not pm._address_is_local(address)


def test_a_refusal_says_why():
    err = pm._blocked(("example.com", 443))
    assert isinstance(err, OSError)
    assert str(err) == ("Private mode blocked a connection to ('example.com', 443): KinematiK is set to keep "
                        "everything on this computer.")


def test_the_guard_follows_the_given_environment(monkeypatch):
    monkeypatch.delenv(pm.ENV, raising=False)
    try:
        assert pm.install_network_guard({pm.ENV: "1"}) is True
    finally:
        pm.remove_network_guard()
    monkeypatch.setenv(pm.ENV, "1")
    assert pm.install_network_guard({}) is False


def test_outside_private_mode_the_guard_changes_nothing(monkeypatch):
    monkeypatch.delenv(pm.ENV, raising=False)
    before = socket.create_connection
    assert pm.install_network_guard() is False
    assert socket.create_connection is before


def test_the_guard_refuses_other_computers_before_any_packet_or_lookup(private, attempts):
    assert pm.install_network_guard() is True
    with pytest.raises(pm.PrivateModeBlocked):
        socket.create_connection(("example.com", 443), timeout=1)
    with pytest.raises(pm.PrivateModeBlocked):
        socket.getaddrinfo("supabase.co", 443)          # no DNS query either: the name itself is private
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
        with pytest.raises(pm.PrivateModeBlocked):
            s.connect(("8.8.8.8", 53))
        with pytest.raises(pm.PrivateModeBlocked):
            s.connect_ex(("8.8.8.8", 53))
    finally:
        s.close()
    with pytest.raises((urllib.error.URLError, pm.PrivateModeBlocked)):
        urllib.request.urlopen("https://translate.google.com/", timeout=2)  # nosec B310: the guard must stop it
    assert attempts[:4] == [("example.com", 443), "supabase.co", ("8.8.8.8", 53), ("8.8.8.8", 53)]
    assert "translate.google.com" in str(attempts[-1])  # refused by name, not handed to a proxy


def test_a_proxy_on_this_computer_cannot_carry_traffic_out(monkeypatch):
    """A local proxy is a loopback connection that forwards everything out, so private mode clears proxy settings
    (found when this suite's own HTTPS proxy carried the request above out of the guard)."""
    monkeypatch.setenv(pm.ENV, "1")
    monkeypatch.setenv("HTTPS_PROXY", "http://127.0.0.1:3128")
    monkeypatch.setenv("http_proxy", "http://127.0.0.1:3128")
    try:
        pm.install_network_guard()
        assert "HTTPS_PROXY" not in os.environ and "http_proxy" not in os.environ
        assert set(urllib.request.getproxies()) <= {"no"}
    finally:
        pm.remove_network_guard()
    assert os.environ["HTTPS_PROXY"] == "http://127.0.0.1:3128"


def test_the_guard_lets_the_local_server_work(private):
    assert pm.install_network_guard() is True
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.bind(("127.0.0.1", 0))
    server.listen(1)
    port = server.getsockname()[1]

    def accept():
        conn, _ = server.accept()
        conn.sendall(b"ok")
        conn.close()
    t = threading.Thread(target=accept)
    t.start()
    with socket.create_connection(("localhost", port), 5) as c:        # timeout passed by position
        assert c.gettimeout() == 5 and c.recv(2) == b"ok"
    t.join(5)
    server.listen(2)
    with socket.create_connection(("127.0.0.1", port), timeout=4) as c:
        assert c.gettimeout() == 4
    probe = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    assert probe.connect_ex(("127.0.0.1", port)) == 0
    probe.close()
    found = socket.getaddrinfo("localhost", port, type=socket.SOCK_STREAM)
    assert found and all(f[1] == socket.SOCK_STREAM and f[4][1] == port for f in found)
    assert socket.getaddrinfo(None, port, socket.AF_INET, socket.SOCK_STREAM, 0, socket.AI_PASSIVE)
    assert {f[4][0] for f in socket.getaddrinfo("127.0.0.5", port, socket.AF_INET)} == {"127.0.0.5"}
    server.close()


def test_the_guard_lets_a_socket_file_work(private, tmp_path):
    pm.install_network_guard()
    path = str(tmp_path / "k.sock")
    server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    server.bind(path)
    server.listen(1)
    client = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    client.connect(path)
    client.close()
    server.close()


def test_installing_twice_does_not_wrap_the_guard_in_itself(private):
    before = (socket.socket.connect, socket.socket.connect_ex, socket.getaddrinfo, socket.create_connection)
    pm.install_network_guard()
    first = socket.create_connection
    assert pm.install_network_guard() is True
    assert socket.create_connection is first
    pm.remove_network_guard()
    assert (socket.socket.connect, socket.socket.connect_ex, socket.getaddrinfo, socket.create_connection) == before
    pm.remove_network_guard()                       # removing twice is harmless
    assert socket.create_connection is before[3]


def test_no_credentials_and_no_analytics_in_private_mode(private, monkeypatch):
    from suspension import analytics
    from suspension.project import _read_credential
    monkeypatch.setenv("SUPABASE_URL", "https://example.supabase.co")
    monkeypatch.setenv("SUPABASE_ANON_KEY", "anon")
    assert _read_credential("SUPABASE_URL") is None
    from suspension.auth import build_auth
    assert build_auth() is None
    assert analytics._opted_out() is True
    sent = []
    monkeypatch.setattr(analytics._SINK, "enqueue", sent.append)
    analytics._sset("enabled", True)
    analytics.tab_open("kinematics")
    assert sent == []
    monkeypatch.delenv(pm.ENV)
    assert _read_credential("SUPABASE_URL") == "https://example.supabase.co"


def test_downloaded_charts_carry_plotly_inline_in_private_mode():
    assert pm.plotly_js_mode({pm.ENV: "1"}) is True
    assert pm.plotly_js_mode({}) == "cdn"


def test_the_launcher_serves_this_computer_only_with_streamlit_statistics_off():
    cmd = pm.build_command(pm.app_path(), port=8600, open_browser=False)
    flags = dict(zip(cmd[5::2], cmd[6::2]))
    assert cmd[1:4] == ["-m", "streamlit", "run"] and cmd[4].endswith("streamlit_app.py")
    assert flags["--server.address"] == "127.0.0.1"
    assert flags["--browser.gatherUsageStats"] == "false"
    assert flags["--server.enableXsrfProtection"] == "true"
    assert flags["--server.enableCORS"] == "true"
    assert flags["--server.port"] == "8600" and flags["--server.headless"] == "true"
    assert dict(zip(*[iter(pm.build_command(pm.app_path())[5:])] * 2))["--server.headless"] == "false"


def test_the_app_sits_next_to_the_package():
    app = pm.app_path()
    assert app.name == "streamlit_app.py" and (app.parent / "suspension" / "private_mode.py").is_file()


def test_the_launcher_prints_or_runs_with_private_mode_set(monkeypatch, capsys, tmp_path):
    monkeypatch.setenv("HTTPS_PROXY", "http://127.0.0.1:9")
    monkeypatch.setenv("KINEMATIK_TEST_KEEP", "kept")
    app = tmp_path / "streamlit_app.py"
    app.write_text("")
    monkeypatch.setattr(pm, "app_path", lambda: app)
    calls = []
    monkeypatch.setattr(subprocess, "call", lambda cmd, cwd, env: calls.append((cmd, cwd, env)) or 0)
    assert pm.main(["--print", "--port", "8600"]) == 0
    out = capsys.readouterr().out
    assert "--server.address 127.0.0.1" in out and "--server.port 8600" in out and calls == []
    assert pm.main(["--no-browser"]) == 0
    (cmd, cwd, env), = calls
    assert env[pm.ENV] == "1" and cwd == str(tmp_path) and cmd[4] == str(app)
    assert dict(zip(cmd[5::2], cmd[6::2]))["--server.headless"] == "true"
    assert not [k for k in env if pm._is_proxy_var(k)]
    assert env["KINEMATIK_TEST_KEEP"] == "kept"                   # everything but the proxy settings is passed on
    assert pm.NOTE in capsys.readouterr().out


def test_the_launcher_opens_a_browser_unless_told_not_to(monkeypatch, tmp_path):
    app = tmp_path / "streamlit_app.py"
    app.write_text("")
    monkeypatch.setattr(pm, "app_path", lambda: app)
    calls = []
    monkeypatch.setattr(subprocess, "call", lambda cmd, cwd, env: calls.append(cmd) or 0)
    assert pm.main([]) == 0
    assert dict(zip(calls[0][5::2], calls[0][6::2]))["--server.headless"] == "false"
    assert "--server.port" not in calls[0]


def test_the_launcher_names_itself_and_checks_the_port(capsys):
    with pytest.raises(SystemExit):
        pm.main(["--help"])
    out = capsys.readouterr().out
    assert out.startswith("usage: kinematik-local") and pm.NOTE in " ".join(out.split())
    with pytest.raises(SystemExit):
        pm.main(["--print", "--port", "eighty"])


def test_the_launcher_explains_itself_outside_a_clone(monkeypatch, tmp_path, capsys):
    monkeypatch.setattr(pm, "app_path", lambda: tmp_path / "streamlit_app.py")
    assert pm.main([]) == 2
    assert capsys.readouterr().err == (
        "kinematik-local runs from a clone of the repository:\n"
        "  git clone https://github.com/frederikexd/kinematik.git\n"
        "  cd kinematik/fsae_suspension && pip install -r requirements.txt -e . && kinematik-local\n")


def _run_app():
    from streamlit.testing.v1 import AppTest
    at = AppTest.from_file(APP, default_timeout=600)
    at.run()
    assert not at.exception, [e.value for e in at.exception]
    return at


def test_the_whole_app_runs_in_private_mode_without_reaching_out(private, attempts):
    at = _run_app()
    page = " ".join(m.value for m in at.markdown)
    assert "fonts.googleapis.com" not in page
    assert any(pm.NOTE in c.value for c in at.caption)
    assert attempts == [], f"the app tried to reach {attempts}"


def test_outside_private_mode_the_page_is_unchanged(monkeypatch):
    monkeypatch.delenv(pm.ENV, raising=False)
    at = _run_app()
    assert "fonts.googleapis.com" in " ".join(m.value for m in at.markdown)
    assert not any(pm.NOTE in c.value for c in at.caption)
