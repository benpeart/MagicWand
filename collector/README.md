# Data-Collection Server

The server behind guided data collection ([design](../docs/data_collection.md)). It serves the participant app and the admin page, keeps the link to the wand, and writes every session to disk as it happens. It runs in Docker on the home server, behind the reverse proxy that already serves the home's other sites, so the wand and the participants' browsers can be anywhere with internet.

```
 Wand ── wss://magicwand.peartcraft.com/wand ──┐
                                          ├─► router :443 ─► Nginx Proxy Manager (HTTPS) ─► mediacenter:8765 ─► magicwand container ─► ./data
 Browser ── https://magicwand.peartcraft.com ──┘
```

The container speaks plain HTTP on one port (8765 on the server). The proxy owns ports 80 and 443 and the certificate, as for the other sites.

## 1. Install on the Server

From the dev PC, copy the server's code to `~/docker/magicwand` on the server:

```powershell
.\tools\deploy_collector.ps1
```

Then on the server, create the secrets and start it:

```bash
cd ~/docker/magicwand
cp .env.example .env && chmod 600 .env
nano .env                      # two passwords and the wand token (below)
docker compose up -d --build
docker compose logs -f         # Ctrl+C to stop watching
```

Make each secret with `python3 -c "import secrets; print(secrets.token_urlsafe(24))"`:

| Setting | Who uses it |
| --- | --- |
| `COLLECTOR_PASSWORD` | Participants (you type it in for them). Something easy to type on a phone is fine; repeated wrong guesses lock that address out for 15 minutes. |
| `COLLECTOR_ADMIN_PASSWORD` | You, for `/admin`. Long and different. |
| `COLLECTOR_WAND_TOKEN` | The wand (24+ characters). Also entered in the wand's setup portal (§3). |

`.env` holds the secrets and never goes into the repository. Changing a password signs out every browser that used it.

## 2. The Proxy Host (Nginx Proxy Manager)

**Hosts → Proxy Hosts → Add Proxy Host:**

* **Details**
  * Domain Names: `magicwand.peartcraft.com`
  * Scheme: `http`, Forward Hostname / IP: `mediacenter` (or the server's IP address), Forward Port: `8765`
  * **Websockets Support: on.** The wand and the app both use WebSockets; without it the wand can't connect.
  * Block Common Exploits: on
* **SSL**
  * SSL Certificate: *Request a new SSL Certificate* (Let's Encrypt)
  * Force SSL: on, HTTP/2 Support: on, HSTS Enabled: on

Nothing else is needed: the proxy already listens on 80 and 443 for every site, gets the certificate on port 80 and serves everything on 443. The name `magicwand.peartcraft.com` must resolve to the home's public IP address (an `A` or `CNAME` DNS record, like the other subdomains).

**At home, add a local DNS record.** Some routers don't let a device on the home network reach the home's own public address ("hairpin NAT"): the wand's connection times out (`ESP_ERR_ESP_TLS_CONNECTION_TIMEOUT` in its log) while the site works from outside. In the router's DNS settings (UniFi: *Settings → Policy Engine → DNS Records*, older versions *Settings → Routing → DNS*), point `magicwand.peartcraft.com` at the server's LAN address (`192.168.2.145`). Devices at home then go straight to the proxy; the certificate still matches because the name is the same.

Check: `https://magicwand.peartcraft.com` shows the sign-in page with a valid certificate, and `https://magicwand.peartcraft.com/admin` asks for the admin password.

## 3. Point the Wand at the Server

The wand needs development firmware (`CONFIG_WAND_COLLECTOR`, on in `sdkconfig.defaults`). In its setup page (the `MagicWand-Setup-XXXX` portal, or `http://<wand IP>/` while it's on USB), under **Wand**:

* **Data collection server:** `wss://magicwand.peartcraft.com/wand`
* **Data collection wand token:** the `COLLECTOR_WAND_TOKEN` value

Save; the wand restarts. From then on, whenever the wand is awake it connects to the server (the admin page lists it, with battery, calibration and Wi-Fi signal), sends its captures there, and streams while a session runs. Clear the URL to send captures to the PC capture server on the local network again ([tools/capture_server.py](../tools/capture_server.md)).

**Away from home**, the wand needs a Wi-Fi network. If it can't find its saved one, picking it up opens the setup portal, where you can enter the local network. A phone hotspot saves that step.

## 4. Day to Day

* **Update:** `.\tools\deploy_collector.ps1 -Restart` from the dev PC (sessions in progress are ended and saved). `~/docker/update.sh magicwand` also rebuilds and restarts it.
* **Get the data:** *Download all data (zip)* on the admin page, or copy it from the server into `data/sessions/` (which git ignores): `scp -r ben@MediaCenter:docker/magicwand/data/sessions data/`.
* **Back up** `~/docker/magicwand/data`. It is the only copy of every recording and of the power log.
* **Logs:** `docker logs magicwand` shows connections, sign-ins and sessions, and a warning when the wand runs short of internal RAM ([data_collection.md §8](../docs/data_collection.md#8-admin-page)).
* **Pages:** `/` is the participant app, `/admin` the admin page, and `/console` a bare session screen for the organizer (start a session, watch the wand live, mark the recording).
* **Power log:** a second container, `magicwand-power-log`, collects the wand's battery records from the MQTT broker on the same machine into `data/power_log.csv`, around the clock ([power log](../tools/power_log.md)). It runs `tools/power_log.py` from the same image (the deploy script copies it in). `docker logs magicwand-power-log` shows each batch. Settings, all optional, in `.env`: `POWER_LOG_BROKER` (default: this machine), `POWER_LOG_DEVICE` (default `magic_wand_001`) and `POWER_LOG_TZ` (default `America/New_York`, the time zone for the CSV's wall times).

## 5. Other Proxies

Any reverse proxy works if it forwards to the container's port, passes WebSockets (`/wand` and `/ws`) and sets `X-Forwarded-For`. In a hand-written nginx site that means `proxy_set_header Upgrade $http_upgrade; proxy_set_header Connection "upgrade";` and `proxy_set_header X-Forwarded-For $proxy_add_x_forwarded_for;`. Behind no proxy at all, set `COLLECTOR_TRUST_PROXY=0` in `docker-compose.yml`, or anyone could fake their address to dodge the sign-in lockout.

## 6. Development

Run it on the dev PC without Docker or HTTPS:

```powershell
.\.venv\Scripts\pip install aiohttp
$env:COLLECTOR_PASSWORD="..."; $env:COLLECTOR_ADMIN_PASSWORD="..."; $env:COLLECTOR_WAND_TOKEN="..."
$env:COLLECTOR_SECURE_COOKIE="0"; $env:COLLECTOR_PORT="5000"
.\.venv\Scripts\python collector\server.py
```

Point the wand at `ws://<PC IP>:5000/wand` (plain `ws://` is for the local network only). The server reads `collector/.env` too. Data goes to `collector/data/` unless `COLLECTOR_DATA` says otherwise.

Tests: `.\.venv\Scripts\python collector\test_collector.py` (the server) and `collector\test_app_browser.py` (the participant app in headless Edge, with a simulated wand); see [Build & Test §1](../docs/build_and_test.md#data-collection-server-tests). Run both before deploying.

| File | What it does |
| --- | --- |
| `server.py` | Routes, sign-in pages, the two WebSockets (`/wand`, `/ws`), the admin API |
| `auth.py` | Passwords, the wand token, signed sign-in cookies, lockout |
| `hub.py` | Connected wands, sessions, the stream lease, what goes into each session |
| `store.py` | People and session files ([layout](../docs/data_collection.md#9-session-data)) |
| `../tools/deploy_collector.ps1` | Copies the code to the server (never `.env` or `data/`), with the repository version |
| `static/` | The pages below, and `spells.json`, the spell list |
| `static/index.html`, `app.js`, `app.css` | The participant app ([design](../docs/data_collection.md#4-the-participant-experience)) |
| `static/curriculum.js` | The tasks each person does, and what comes next |
| `static/spells.js` | Spell drawings and `pathDistance`, which judges what a capture looks like |
| `static/rewards.js`, `sound.js` | Stars flying to the counter; chimes and spoken prompts |
| `static/admin.html`, `admin.js` | The admin page |
| `static/console.html`, `console.js` | The organizer's console |
| `static/login.html`, `login.js` | Sign-in |
| `static/style.css` | The look shared by every page |
| `test_collector.py`, `test_app_browser.py` | Tests (above) |
