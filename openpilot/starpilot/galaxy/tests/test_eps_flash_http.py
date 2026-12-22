"""EPS flasher writes need a signed-in session and a direct local connection; the remote tunnel can only watch."""
import http.client
import json
import threading
from types import SimpleNamespace
from unittest.mock import patch

from openpilot.starpilot.galaxy.access import GalaxyAccessOwner
from openpilot.starpilot.galaxy.eps_flash import EpsFlash
from openpilot.starpilot.galaxy.server import make_server
from openpilot.starpilot.galaxy.tests.test_eps_flash import car, rwd_image


def test_http_session_local_only_writes_and_upload(tmp_path, monkeypatch):
  monkeypatch.setenv("EPS_FLASH_STATE_DIR", str(tmp_path / "state"))
  context = SimpleNamespace(sample=lambda: SimpleNamespace(cp=car(), cp_raw=b"cp", parked=True), close=lambda: None)
  owner = EpsFlash(context, upload_dir=tmp_path / "uploads")
  monkeypatch.setattr(owner.cli(), "find_images", list)
  access = GalaxyAccessOwner(tmp_path / "access")
  assert access.configure("password123", lambda: True)
  server = make_server(port=0, owner=access, parked=lambda: True, eps_flash=owner)
  worker = threading.Thread(target=server.serve_forever, kwargs={"poll_interval": .01}, daemon=True)
  worker.start()

  def request(path, body=None, cookie="", content_type="application/json", extra=None):
    connection = http.client.HTTPConnection("127.0.0.1", server.server_port, timeout=3)
    headers = {"Cookie": cookie, **(extra or {})}
    if body is not None:
      headers["Content-Type"] = content_type
      headers["Origin"] = f"http://127.0.0.1:{server.server_port}"
      body = json.dumps(body) if isinstance(body, dict) else body
    try:
      connection.request("POST" if body is not None else "GET", path, body, headers)
      response = connection.getresponse()
      return response.status, json.loads(response.read()), dict(response.getheaders())
    finally:
      connection.close()

  try:
    assert request("/api/eps-flash")[0] == 401
    code, _, headers = request("/api/auth/login", {"password": "password123"})
    assert code == 200
    cookie = headers["Set-Cookie"].split(";", 1)[0]
    image = rwd_image()
    with patch("openpilot.starpilot.galaxy.server.direct_local_connection", return_value=False):
      code, page, _ = request("/api/eps-flash", cookie=cookie)
      assert code == 200 and page["local"] is False and page["images"] == []
      for path, body, kind in (("/api/eps-flash/start", {"image": "x"}, "application/json"),
                               ("/api/eps-flash/command", {"action": "abort"}, "application/json"),
                               ("/api/eps-flash/upload", image, "application/octet-stream")):
        code, result, _ = request(path, body, cookie, kind, {"X-File-Name": "good.rwd"})
        assert code == 403 and result["code"] == "local_only"
      assert not (tmp_path / "uploads").exists()
    with patch("openpilot.starpilot.galaxy.server.direct_local_connection", return_value=True):
      assert request("/api/eps-flash/upload", image, "", "application/octet-stream", {"X-File-Name": "good.rwd"})[0] == 401
      assert request("/api/eps-flash/upload", image, cookie, "application/json", {"X-File-Name": "good.rwd"})[0] == 415
      assert request("/api/eps-flash/upload", image, cookie, "application/octet-stream", {"X-File-Name": "../good.rwd"})[0] == 400
      code, result, _ = request("/api/eps-flash/upload", image, cookie, "application/octet-stream", {"X-File-Name": "good.rwd"})
      assert code == 200 and result["saved"]
      code, page, _ = request("/api/eps-flash", cookie=cookie)
      assert code == 200 and page["local"] is True and [i["name"] for i in page["images"]] == ["good.rwd"]
      assert request("/api/eps-flash/start", {"image": result["id"], "bogus": 1}, cookie)[0] == 400
      assert request("/api/eps-flash/command", {"action": "abort"}, cookie)[0] == 409
      assert request("/api/eps-flash/command", {"action": "flash", "args": {"confirm": "nope"}}, cookie)[0] == 409
  finally:
    server.shutdown()
    worker.join(timeout=2)
    server.server_close()
