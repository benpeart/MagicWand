"""Sign-in for the data-collection server.

Three secrets, all from the environment (collector/.env, never the repo):
  COLLECTOR_PASSWORD        participants (the app)
  COLLECTOR_ADMIN_PASSWORD  the organizer (app and /admin)
  COLLECTOR_WAND_TOKEN      the wand's link (Authorization: Bearer ...)

A signed sign-in cookie keeps a browser signed in for COLLECTOR_LOGIN_DAYS.
The signing key includes the password, so changing a password signs out
every browser that used it. Repeated failures (sign-in or wand token) from
one address lock it out for a while.
"""

from __future__ import annotations

import base64
import hashlib
import hmac
import json
import os
import secrets
import time
from collections import defaultdict, deque
from pathlib import Path

COOKIE = "wand_collector"
MAX_FAILURES = 8
FAILURE_WINDOW_S = 15 * 60


class Auth:
    def __init__(self, password: str, admin_password: str, wand_token: str, secret: bytes, login_days: float):
        if len(password) < 8 or len(admin_password) < 8:
            raise ValueError("COLLECTOR_PASSWORD and COLLECTOR_ADMIN_PASSWORD need at least 8 characters")
        if password == admin_password:
            raise ValueError("COLLECTOR_PASSWORD and COLLECTOR_ADMIN_PASSWORD must differ")
        if len(wand_token) < 24:
            raise ValueError("COLLECTOR_WAND_TOKEN needs at least 24 characters")
        self._passwords = {"participant": password, "admin": admin_password}
        self._wand_token = wand_token.encode()
        self._secret = secret
        self.max_age = int(login_days * 86400)
        self._failures: dict[str, deque] = defaultdict(deque)

    @staticmethod
    def load_secret(data_dir: Path) -> bytes:
        """COLLECTOR_SECRET, or a random key kept in the data folder."""
        env = os.environ.get("COLLECTOR_SECRET")
        if env:
            return env.encode()
        path = Path(data_dir) / ".cookie_secret"
        if not path.exists():
            path.write_bytes(secrets.token_bytes(32))
            try:
                path.chmod(0o600)
            except OSError:
                pass
        return path.read_bytes()

    # ---- lockout ---------------------------------------------------------

    def locked_out(self, ip: str) -> bool:
        q = self._failures[ip]
        while q and time.monotonic() - q[0] > FAILURE_WINDOW_S:
            q.popleft()
        if not q:
            self._failures.pop(ip, None)
        return len(q) >= MAX_FAILURES

    def failed(self, ip: str) -> None:
        self._failures[ip].append(time.monotonic())

    # ---- passwords and tokens --------------------------------------------

    def check_password(self, password: str) -> str | None:
        """The role this password signs in as, or None."""
        given = password.encode()
        role = None
        for r, p in self._passwords.items():  # Compare against both, always, in constant time
            if hmac.compare_digest(given, p.encode()):
                role = r
        return role

    def check_wand_token(self, header: str | None) -> bool:
        if not header or not header.startswith("Bearer "):
            return False
        return hmac.compare_digest(header[7:].strip().encode(), self._wand_token)

    # ---- cookie ----------------------------------------------------------

    def _key(self, role: str) -> bytes:
        return hashlib.sha256(self._secret + b"\0" + role.encode() + b"\0" + self._passwords[role].encode()).digest()

    def make_cookie(self, role: str) -> str:
        body = base64.urlsafe_b64encode(
            json.dumps({"r": role, "exp": int(time.time()) + self.max_age}).encode()
        ).decode().rstrip("=")
        sig = hmac.new(self._key(role), body.encode(), hashlib.sha256).hexdigest()
        return f"{body}.{sig}"

    def role_from_cookie(self, value: str | None) -> str | None:
        if not value or "." not in value:
            return None
        body, sig = value.rsplit(".", 1)
        try:
            data = json.loads(base64.urlsafe_b64decode(body + "=" * (-len(body) % 4)))
            role = data["r"]
            exp = int(data["exp"])
        except (ValueError, KeyError, TypeError):
            return None
        if role not in self._passwords or exp < time.time():
            return None
        good = hmac.new(self._key(role), body.encode(), hashlib.sha256).hexdigest()
        return role if hmac.compare_digest(sig, good) else None
