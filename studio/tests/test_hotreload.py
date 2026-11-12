"""Hot reload: the file watcher's events and the /api/hot stream (perceptx_studio/hotreload.py)."""
import json
import time
import urllib.error
import urllib.request

import pytest

from perceptx_studio import hotreload
from perceptx_studio.http_static import StaticServer


@pytest.fixture
def tree(tmp_path, monkeypatch):
    monkeypatch.setattr(hotreload, "POLL_S", 0.05)
    monkeypatch.setattr(hotreload, "QUIET_S", 0.05)
    monkeypatch.setattr(hotreload, "SERVER_QUIET_S", 0.1)
    web, robots, code = tmp_path / "web", tmp_path / "robots", tmp_path / "code"
    (web / "css").mkdir(parents=True)
    (web / "js").mkdir()
    (web / "css" / "a.css").write_text("a{}")
    (web / "js" / "app.js").write_text("1")
    (robots / "bot" / "mjcf").mkdir(parents=True)
    (robots / "bot" / "docs").mkdir()
    (robots / "bot" / "robot.yaml").write_text("id: bot")
    (robots / "bot" / "mjcf" / "bot.xml").write_text("<mujoco/>")
    code.mkdir()
    (code / "server.py").write_text("x = 1")
    hub, server = hotreload.Hub(), []
    hub.start(web, robots, [code], server.append)
    q = hub.subscribe()
    time.sleep(0.2)
    yield web, robots, code, q, server
    hub.stop()


def nxt(q, timeout=3.0):
    return q.get(timeout=timeout)


def test_css_change_restyles_and_other_web_files_reload(tree):
    web, _, _, q, server = tree
    (web / "css" / "a.css").write_text("a{color:red}")
    assert nxt(q) == {"kind": "css", "files": ["css/a.css"]}
    (web / "js" / "app.js").write_text("22")
    assert nxt(q)["kind"] == "page"
    (web / "js" / "new.js").write_text("3")          # a new file and a removed one count too
    assert nxt(q)["files"] == ["js/new.js"]
    (web / "js" / "new.js").unlink()
    assert nxt(q)["kind"] == "page"
    assert server == []


def test_editor_leftovers_are_ignored(tree):
    web, _, _, q, _ = tree
    (web / "js" / ".app.js.swp").write_text("x")
    (web / "js" / "app.js~").write_text("x")
    time.sleep(0.4)
    assert q.empty()


def test_robot_docs_reload_pages_and_models_and_code_ask_for_a_restart(tree):
    _, robots, code, q, server = tree
    (robots / "bot" / "docs" / "BUILD.md").write_text("# hi")
    assert nxt(q)["kind"] == "page"
    (robots / "bot" / "mjcf" / "bot.xml").write_text("<mujoco model='b'/>")
    (code / "server.py").write_text("x = 2")
    deadline = time.time() + 3
    while not server and time.time() < deadline:
        time.sleep(0.05)
    assert sorted(p.rsplit("/", 1)[1] for p in server[0]) == ["bot.xml", "server.py"]
    assert q.empty()                                  # the restart reloads the pages, not an event


def test_stream_is_404_when_off_and_sends_hello_then_events_when_on(tmp_path, monkeypatch):
    (tmp_path / "index.html").write_text("ok")
    srv = StaticServer(tmp_path, "127.0.0.1", 0)
    srv.start()
    hub = hotreload.Hub()
    monkeypatch.setattr(hotreload, "HUB", hub)
    try:
        with pytest.raises(urllib.error.HTTPError) as e:
            urllib.request.urlopen(f"http://127.0.0.1:{srv.port}/api/hot", timeout=3)
        assert e.value.code == 404
        hub.enabled = True
        r = urllib.request.urlopen(f"http://127.0.0.1:{srv.port}/api/hot", timeout=3)
        assert r.headers["Content-Type"].startswith("text/event-stream")
        assert r.readline().startswith(b"retry:")
        r.readline()
        assert json.loads(r.readline()[6:]) == {"kind": "hello", "boot": hub.boot}
        r.readline()
        hub.publish({"kind": "ports", "ports": ["/dev/ttyUSB0"]})
        assert json.loads(r.readline()[6:])["kind"] == "ports"
        hub.publish(None)                             # closing the hub ends the stream
        r.readline()
        assert r.readline() == b""
    finally:
        srv.stop()
