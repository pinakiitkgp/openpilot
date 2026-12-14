"""Konik API helpers: auth token, route file listing and in-memory segment download.

Auth is read at runtime, never stored in the repo: env KONIK_TOKEN, else the Konik credential file
(~/.comma/auth-konik.json, the same file openpilot/tools/lib/auth_config.py writes for provider
'konik'), or the "tokens" entry keyed by the Konik API host in ~/.comma/auth.json. That file's
top-level access_token (the comma.ai credential) is never read, so a comma.ai token cannot
be sent to Konik. The token reaches curl on stdin only, so it does not show up in `ps`.

auth_config itself is not imported: it pulls in openpilot.common.hardware and starpilot state, which
a laptop analysis script should not need. token() mirrors its file rules for provider 'konik':
file auth-konik.json under Paths.config_root() (PC: ~/.comma), JSON object, "provider" == "konik"
(an untagged file is historical comma data and is rejected), "access_token" a non-empty string.
"""
import json
import os
import subprocess
from urllib.parse import urlparse

from tools.konik import plain_http

KONIK_API_HOST = "https://api.konik.ai"
KONIK_AUTH_FILE = "auth-konik.json"


class KonikAuthError(Exception):
  pass


def config_root() -> str:
  return os.path.join(os.path.expanduser("~"), ".comma")


def token() -> str | None:
  """Konik JWT from env KONIK_TOKEN or ~/.comma/auth-konik.json (provider 'konik'); None if absent."""
  env = os.environ.get("KONIK_TOKEN")
  if env and env.strip():
    return env.strip()
  def _load(name):
    try:
      with open(os.path.join(config_root(), name)) as f:
        auth = json.load(f)
    except (OSError, ValueError):
      return None
    return auth if isinstance(auth, dict) else None

  def _ok(t):
    return t.strip() if isinstance(t, str) and t.strip() else None

  auth = _load(KONIK_AUTH_FILE)
  if auth and auth.get("provider") == "konik" and _ok(auth.get("access_token")):
    return _ok(auth.get("access_token"))
  # Multi-host store: only an entry keyed by the Konik API host is used, never the file's own
  # top-level access_token (that is the comma.ai credential).
  shared = _load("auth.json")
  tokens = shared.get("tokens") if shared else None
  if isinstance(tokens, dict):
    return _ok(tokens.get(KONIK_API_HOST.rstrip("/").lower()))
  return None


def _esc(value: str) -> str:
  return value.replace("\\", "\\\\").replace('"', '\\"')


def segment_urls(route: str, dongle: str, tok: str, host: str = KONIK_API_HOST, kind: str = "logs") -> dict[int, str]:
  """{segment number: signed URL} for 'logs' (rlog), 'qlogs', 'cameras' ... of DONGLE|ROUTE.

  Raises plain_http.HttpError (the message starts with the HTTP status) on a failed request."""
  files = plain_http.get_json(f"{host}/v1/route/{dongle}|{route}/files", headers={"Authorization": "JWT " + tok})
  return {int(u.split("?")[0].split("/")[-2]): u for u in files.get(kind, [])}


def download(url: str, tok: str, max_time: int = 600, host: str = KONIK_API_HOST) -> bytes:
  """Fetch one segment file into memory with curl (token on stdin). Raises RuntimeError on failure.

  The listed URLs are pre-signed (the signature is in the query string), so the JWT is only sent when
  the URL is on the Konik API host itself, never to a storage/CDN host."""
  lines = [f'url = "{_esc(url)}"']
  if urlparse(url).hostname == urlparse(host).hostname:
    lines.append(f'header = "{_esc("Authorization: JWT " + tok)}"')
  lines += ["fail", "silent", "show-error", "location"]
  res = subprocess.run(["curl", "-K", "-", "--retry", "3", "--max-time", str(max_time)],
                       input=("\n".join(lines) + "\n").encode(), capture_output=True)
  if res.returncode != 0 or not res.stdout:
    raise RuntimeError(f"download failed (curl exit {res.returncode}): {res.stderr.decode(errors='replace')[:200]}")
  return res.stdout
