import json
import os

import pytest

from tools.konik import client


@pytest.fixture
def home(tmp_path, monkeypatch):
  monkeypatch.setenv("HOME", str(tmp_path))
  monkeypatch.delenv("KONIK_TOKEN", raising=False)
  monkeypatch.delenv("COMMA_TOKEN", raising=False)
  (tmp_path / ".comma").mkdir()
  return tmp_path / ".comma"


def test_comma_top_level_token_and_env_are_never_used(home, monkeypatch):
  (home / "auth.json").write_text(json.dumps({"access_token": "FAKE-COMMA"}))
  monkeypatch.setenv("COMMA_TOKEN", "FAKE-COMMA-ENV")
  assert client.token() is None


def test_konik_file_gives_konik_token(home):
  (home / "auth-konik.json").write_text(json.dumps({"provider": "konik", "access_token": "FAKE-KONIK"}))
  assert client.token() == "FAKE-KONIK"


def test_konik_file_with_wrong_or_missing_provider_is_rejected(home):
  (home / "auth-konik.json").write_text(json.dumps({"access_token": "FAKE-UNTAGGED"}))
  assert client.token() is None
  (home / "auth-konik.json").write_text(json.dumps({"provider": "comma", "access_token": "FAKE"}))
  assert client.token() is None


def test_env_override_and_garbage_file(home, monkeypatch):
  (home / "auth-konik.json").write_text("not json")
  assert client.token() is None
  monkeypatch.setenv("KONIK_TOKEN", "FAKE-ENV")
  assert client.token() == "FAKE-ENV"


def test_jwt_only_goes_to_the_konik_host(monkeypatch):
  sent = []

  class R:
    returncode, stdout, stderr = 0, b"x", b""

  def fake_run(cmd, input, capture_output):
    sent.append(input.decode())
    return R()

  monkeypatch.setattr(client.subprocess, "run", fake_run)
  client.download("https://blob.example.com/seg/0/rlog.zst?sig=abc", "FAKE-TOK")
  client.download("https://api.konik.ai/seg/0/rlog.zst", "FAKE-TOK")
  assert "FAKE-TOK" not in sent[0]
  assert "FAKE-TOK" in sent[1]


def test_auth_json_host_keyed_konik_entry_is_used_but_not_its_top_level_token(home):
  import json
  (home / "auth.json").write_text(json.dumps({"access_token": "comma-tok", "tokens": {"https://api.konik.ai": "konik-tok"}}))
  assert client.token() == "konik-tok"
  (home / "auth.json").write_text(json.dumps({"access_token": "comma-tok", "tokens": {"https://api.commadotai.com": "x"}}))
  assert client.token() is None
