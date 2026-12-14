"""Konik API helpers: auth token, route file listing and in-memory segment download.

Auth is read at runtime, never stored in the repo: env KONIK_TOKEN / COMMA_TOKEN first, then the
user's existing ~/.comma/auth-konik.json or ~/.comma/auth.json (and /tmp/.comma/ on a device).
The token reaches curl on stdin only, so it does not show up in `ps`.
"""
import json
import os
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import plain_http  # noqa: E402

KONIK_API_HOST = "https://api.konik.ai"


def token(host: str = KONIK_API_HOST) -> str | None:
  for env in ("KONIK_TOKEN", "COMMA_TOKEN"):
    if os.environ.get(env):
      return os.environ[env]
  for d in (os.path.expanduser("~/.comma"), "/tmp/.comma"):
    for name in ("auth-konik.json", "auth.json"):
      try:
        with open(os.path.join(d, name)) as f:
          auth = json.load(f)
        t = auth.get("tokens", {}).get(host.rstrip("/").lower()) or auth.get("access_token")
        if isinstance(t, str) and t.strip():
          return t
      except Exception:
        continue
  return None


def _esc(value: str) -> str:
  return value.replace("\\", "\\\\").replace('"', '\\"')


def segment_urls(route: str, dongle: str, tok: str, host: str = KONIK_API_HOST, kind: str = "logs") -> dict[int, str]:
  """{segment number: signed URL} for 'logs' (rlog), 'qlogs', 'cameras' ... of DONGLE|ROUTE."""
  files = plain_http.get_json(f"{host}/v1/route/{dongle}|{route}/files", headers={"Authorization": "JWT " + tok})
  return {int(u.split("?")[0].split("/")[-2]): u for u in files.get(kind, [])}


def download(url: str, tok: str, max_time: int = 600) -> bytes:
  """Fetch one segment file into memory with curl (token on stdin). Raises RuntimeError on failure."""
  cfg = "\n".join([f'url = "{_esc(url)}"', f'header = "{_esc("Authorization: JWT " + tok)}"',
                   "fail", "silent", "show-error", "location"]) + "\n"
  res = subprocess.run(["curl", "-K", "-", "--retry", "3", "--max-time", str(max_time)],
                       input=cfg.encode(), capture_output=True)
  if res.returncode != 0 or not res.stdout:
    raise RuntimeError(f"download failed (curl exit {res.returncode}): {res.stderr.decode(errors='replace')[:200]}")
  return res.stdout
