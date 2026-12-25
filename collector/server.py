"""Magic Wand data-collection server (docs/data_collection.md).

Serves the participant app, the admin page and the wand link, and writes
every session to the data folder as it happens. Run it with Docker on the
home server (collector/README.md), or locally for development:

    python collector/server.py            # settings from the environment / collector/.env
"""

from __future__ import annotations

import asyncio
import json
import logging
import os
import tempfile
import time
import zipfile
from pathlib import Path
from urllib.parse import urlsplit

from aiohttp import WSMsgType, web

from auth import COOKIE, Auth
from hub import Hub
from store import PERSON_ID_RE, Store

log = logging.getLogger("collector")
HERE = Path(__file__).resolve().parent
STATIC = HERE / "static"

FAILED_SIGNIN_DELAY_S = 1.0  # Slows guessing
PUBLIC_PATHS = {"/login", "/logout", "/healthz", "/wand"}
CSP = (
    "default-src 'self'; img-src 'self' data:; style-src 'self'; script-src 'self'; "
    "connect-src 'self'; media-src 'self' data:; frame-ancestors 'none'; base-uri 'none'; form-action 'self'"
)

AUTH = web.AppKey("auth", Auth)
HUB = web.AppKey("hub", Hub)
STORE = web.AppKey("store", Store)
CONFIG = web.AppKey("config", dict)
ROLE = web.RequestKey("role", str)


def load_env_file(path: Path) -> None:
    """KEY=value lines into os.environ (values already set win). Docker passes them itself."""
    if not path.exists():
        return
    for line in path.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        key, value = line.split("=", 1)
        os.environ.setdefault(key.strip(), value.strip().strip('"').strip("'"))


def read_version() -> str:
    """The repository version the deploy wrote to VERSION (git describe), or "dev"."""
    path = HERE / "VERSION"
    return path.read_text(encoding="utf-8").strip() if path.exists() else "dev"


def client_ip(request: web.Request) -> str:
    if request.app[CONFIG]["trust_proxy"]:
        fwd = request.headers.get("X-Forwarded-For")
        if fwd:
            return fwd.split(",")[-1].strip()  # The address the proxy saw
    return request.remote or "?"


def role_of(request: web.Request) -> str | None:
    return request.app[AUTH].role_from_cookie(request.cookies.get(COOKIE))


# ---- middleware ----------------------------------------------------------


@web.middleware
async def security_headers(request: web.Request, handler):
    resp = await handler(request)
    resp.headers.setdefault("Content-Security-Policy", CSP)
    resp.headers.setdefault("X-Content-Type-Options", "nosniff")
    resp.headers.setdefault("Referrer-Policy", "same-origin")
    resp.headers.setdefault("Permissions-Policy", "camera=(), microphone=(), geolocation=()")
    if request.path.startswith("/static/"):
        # Ask before reusing a copy (the ETag makes that cheap), or browsers keep
        # running the old app for a while after an update
        resp.headers.setdefault("Cache-Control", "no-cache")
    return resp


@web.middleware
async def require_sign_in(request: web.Request, handler):
    path = request.path
    if path in PUBLIC_PATHS or path.startswith("/static/"):
        return await handler(request)
    role = role_of(request)
    needs_admin = path.startswith("/admin") or path.startswith("/api/admin")
    if role is None or (needs_admin and role != "admin"):
        if path.startswith("/api/") or path == "/ws":
            raise web.HTTPUnauthorized(text=json.dumps({"error": "Sign in first"}), content_type="application/json")
        raise web.HTTPSeeOther(f"/login?next={path}" + ("&admin=1" if needs_admin else ""))
    request[ROLE] = role
    return await handler(request)


# ---- sign-in ---------------------------------------------------------------


def _redirect(location: str) -> web.Response:
    return web.Response(status=303, headers={"Location": location})


def _safe_next(value: str | None) -> str:
    if not value or not value.startswith("/") or value.startswith("//") or "\\" in value:
        return "/"
    return value


async def login_page(request: web.Request):
    return web.FileResponse(STATIC / "login.html", headers={"Cache-Control": "no-store"})


async def login_post(request: web.Request):
    auth = request.app[AUTH]
    ip = client_ip(request)
    form = await request.post()
    nxt = _safe_next(form.get("next"))
    if auth.locked_out(ip):
        log.warning("Sign-in from %s refused: locked out", ip)
        return _redirect("/login?error=locked&next=" + nxt)
    role = auth.check_password(str(form.get("password", "")))
    if role is None or (nxt.startswith("/admin") and role != "admin"):
        auth.failed(ip)
        log.warning("Failed sign-in from %s", ip)
        await asyncio.sleep(FAILED_SIGNIN_DELAY_S)
        return _redirect("/login?error=wrong&next=" + nxt)
    log.info("Signed in from %s as %s", ip, role)
    resp = _redirect(nxt)
    resp.set_cookie(
        COOKIE,
        auth.make_cookie(role),
        max_age=auth.max_age,
        httponly=True,
        secure=request.app[CONFIG]["secure_cookie"],
        samesite="Lax",
        path="/",
    )
    return resp


async def logout(request: web.Request):
    resp = _redirect("/login")
    resp.del_cookie(COOKIE, path="/")
    return resp


async def healthz(request: web.Request):
    return web.json_response({"ok": True})


# ---- pages -----------------------------------------------------------------


async def index_page(request: web.Request):
    return web.FileResponse(STATIC / "index.html", headers={"Cache-Control": "no-store"})


async def console_page(request: web.Request):
    return web.FileResponse(STATIC / "console.html", headers={"Cache-Control": "no-store"})


async def admin_page(request: web.Request):
    return web.FileResponse(STATIC / "admin.html", headers={"Cache-Control": "no-store"})


# ---- API -------------------------------------------------------------------


def _bad(msg: str, status=400):
    return web.json_response({"error": msg}, status=status)


async def api_me(request: web.Request):
    return web.json_response({"role": request[ROLE], "version": request.app[HUB].app_version})


async def api_people(request: web.Request):
    return web.json_response({"people": request.app[STORE].list_people()})


async def api_add_person(request: web.Request):
    try:
        body = await request.json()
        person = request.app[STORE].add_person(body.get("name"), body.get("age_group"), body.get("hand"))
    except (ValueError, AttributeError) as e:
        return _bad(str(e) or "Bad request")
    log.info("New person %s", person["id"])
    return web.json_response(person)


async def api_update_person(request: web.Request):
    pid = request.match_info["pid"]
    try:
        body = await request.json()
        if not isinstance(body, dict):
            raise ValueError("Bad request")
        fields = {k: body[k] for k in ("progress", "points", "hand", "age_group") if k in body}
        person = request.app[STORE].update_person(pid, **fields)
    except KeyError:
        return _bad("Unknown person", 404)
    except ValueError as e:
        return _bad(str(e))
    return web.json_response(person)


async def api_admin_overview(request: web.Request):
    store, hub = request.app[STORE], request.app[HUB]
    people = []
    for p in store.list_people():
        p["sessions"] = store.list_sessions(p["id"])
        people.append(p)
    live = [
        {"session": s.id, "person": s.person_id, "device_id": s.device_id, "health": s.health, "browsers": len(s.browsers)}
        for s in hub.sessions.values()
    ]
    return web.json_response({"wands": hub.wand_list(), "people": people, "live": live})


async def api_admin_delete_person(request: web.Request):
    pid = request.match_info["pid"]
    hub = request.app[HUB]
    if any(s.person_id == pid for s in hub.sessions.values()):
        return _bad("That person has a session running", 409)
    try:
        request.app[STORE].delete_person(pid)
    except KeyError:
        return _bad("Unknown person", 404)
    log.info("Deleted person %s and their data", pid)
    return web.json_response({"ok": True})


def _zip_data(root: Path, out: Path) -> None:
    with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED, compresslevel=6) as z:
        for sub in ("sessions", "unassigned"):
            base = root / sub
            if not base.exists():
                continue
            for path in sorted(base.rglob("*")):
                if path.is_file() and not path.name.endswith(".tmp"):
                    z.write(path, path.relative_to(root).as_posix())


async def api_admin_download(request: web.Request):
    root = request.app[STORE].root
    fd, tmp = tempfile.mkstemp(suffix=".zip")
    os.close(fd)
    tmp_path = Path(tmp)
    try:
        await asyncio.to_thread(_zip_data, root, tmp_path)
        name = f"wand-data-{time.strftime('%Y%m%d-%H%M%S')}.zip"
        resp = web.StreamResponse(
            headers={"Content-Type": "application/zip", "Content-Disposition": f'attachment; filename="{name}"'}
        )
        resp.content_length = tmp_path.stat().st_size
        await resp.prepare(request)
        with open(tmp_path, "rb") as f:
            while chunk := f.read(1 << 20):
                await resp.write(chunk)
        await resp.write_eof()
        return resp
    finally:
        tmp_path.unlink(missing_ok=True)


# ---- WebSockets --------------------------------------------------------------


async def wand_ws(request: web.Request):
    auth, hub = request.app[AUTH], request.app[HUB]
    ip = client_ip(request)
    if auth.locked_out(ip):
        raise web.HTTPTooManyRequests()
    if not auth.check_wand_token(request.headers.get("Authorization")):
        auth.failed(ip)
        log.warning("Wand link from %s refused: bad token", ip)
        raise web.HTTPUnauthorized()

    ws = web.WebSocketResponse(heartbeat=20, max_msg_size=512 * 1024)
    await ws.prepare(request)
    try:
        first = await ws.receive(timeout=10)
    except asyncio.TimeoutError:
        await ws.close(message=b"no hello")
        return ws
    hello = None
    if first.type == WSMsgType.TEXT:
        try:
            hello = json.loads(first.data)
        except ValueError:
            pass
    wand = await hub.wand_connected(ws, hello) if isinstance(hello, dict) and hello.get("type") == "hello" else None
    if wand is None:
        await ws.close(message=b"bad hello")
        return ws
    try:
        async for msg in ws:
            if msg.type == WSMsgType.BINARY:
                await hub.wand_records(wand, msg.data)
            elif msg.type == WSMsgType.TEXT:
                await hub.wand_text(wand, msg.data)
            elif msg.type == WSMsgType.ERROR:
                log.warning("Wand %s link error: %s", wand.device_id, ws.exception())
    finally:
        await hub.wand_disconnected(wand)
    return ws


async def browser_ws(request: web.Request):
    origin = request.headers.get("Origin")
    if origin and urlsplit(origin).netloc != request.host:
        raise web.HTTPForbidden(text="Wrong origin")
    hub = request.app[HUB]
    ws = web.WebSocketResponse(heartbeat=30, max_msg_size=256 * 1024)
    await ws.prepare(request)
    hub.lobby.add(ws)
    current = None
    try:
        async for msg in ws:
            if msg.type != WSMsgType.TEXT:
                continue
            try:
                data = json.loads(msg.data)
                if not isinstance(data, dict):
                    raise ValueError("Bad request")
                current = await hub.browser_message(ws, data, current)
            except (ValueError, KeyError, TypeError) as e:
                await ws.send_str(json.dumps({"type": "error", "message": str(e) or "Bad request"}))
            if current is not None and current.session.closed:
                current = None
    finally:
        await hub.browser_left(ws, current)
    return ws


# ---- app -------------------------------------------------------------------


def make_app(data_dir: Path, password: str, admin_password: str, wand_token: str, *, secure_cookie=True,
             trust_proxy=False, login_days=7.0, version="dev", secret: bytes | None = None) -> web.Application:
    store = Store(data_dir)
    app = web.Application(middlewares=[security_headers, require_sign_in], client_max_size=1 << 20)
    app[STORE] = store
    app[AUTH] = Auth(password, admin_password, wand_token, secret or Auth.load_secret(data_dir), login_days)
    app[HUB] = Hub(store, version)
    app[CONFIG] = {"secure_cookie": secure_cookie, "trust_proxy": trust_proxy}

    app.router.add_get("/login", login_page)
    app.router.add_post("/login", login_post)
    app.router.add_get("/logout", logout)
    app.router.add_get("/healthz", healthz)
    app.router.add_get("/", index_page)
    app.router.add_get("/console", console_page)
    app.router.add_get("/admin", admin_page)
    app.router.add_get("/api/me", api_me)
    app.router.add_get("/api/people", api_people)
    app.router.add_post("/api/people", api_add_person)
    app.router.add_patch("/api/people/{pid}", api_update_person)
    app.router.add_get("/api/admin/overview", api_admin_overview)
    app.router.add_delete("/api/admin/people/{pid}", api_admin_delete_person)
    app.router.add_get("/api/admin/download", api_admin_download)
    app.router.add_get("/wand", wand_ws)
    app.router.add_get("/ws", browser_ws)
    app.router.add_static("/static/", STATIC, append_version=True)

    async def on_shutdown(app):
        await app[HUB].shutdown()

    app.on_shutdown.append(on_shutdown)
    return app


def main() -> None:
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    load_env_file(HERE / ".env")
    env = os.environ
    missing = [k for k in ("COLLECTOR_PASSWORD", "COLLECTOR_ADMIN_PASSWORD", "COLLECTOR_WAND_TOKEN") if not env.get(k)]
    if missing:
        raise SystemExit(f"Set {', '.join(missing)} (see collector/.env.example)")
    data_dir = Path(env.get("COLLECTOR_DATA", HERE / "data"))
    data_dir.mkdir(parents=True, exist_ok=True)
    try:
        app = make_app(
            data_dir,
            env["COLLECTOR_PASSWORD"],
            env["COLLECTOR_ADMIN_PASSWORD"],
            env["COLLECTOR_WAND_TOKEN"],
            secure_cookie=env.get("COLLECTOR_SECURE_COOKIE", "1") != "0",
            trust_proxy=env.get("COLLECTOR_TRUST_PROXY", "0") == "1",
            login_days=float(env.get("COLLECTOR_LOGIN_DAYS", "7")),
            version=env.get("COLLECTOR_VERSION") or read_version(),
        )
    except ValueError as e:
        raise SystemExit(str(e))
    port = int(env.get("COLLECTOR_PORT", "8080"))
    log.info("Data in %s; listening on port %d", data_dir, port)
    web.run_app(app, host=env.get("COLLECTOR_HOST", "0.0.0.0"), port=port, access_log=None, print=None)


if __name__ == "__main__":
    main()
