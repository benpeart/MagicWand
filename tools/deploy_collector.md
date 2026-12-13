# deploy_collector.ps1 — Deploying the Data-Collection Server

[tools/deploy_collector.ps1](deploy_collector.ps1) · [All tools](README.md)

Copies the data-collection server ([collector/](../collector/)) from this PC to the home server, and optionally rebuilds and restarts it. Installing the server the first time, and its day-to-day running, are in [collector/README.md](../collector/README.md).

```powershell
.\tools\deploy_collector.ps1             # copy only
.\tools\deploy_collector.ps1 -Restart    # copy, then rebuild and restart the containers
```

| Parameter | Default | Meaning |
| :--- | :--- | :--- |
| `-Server` | the home server's ssh login | Where to copy to; ssh must sign in with a key |
| `-Folder` | `docker/magicwand` | The server folder, relative to the home folder |
| `-Restart` | off | Run `docker compose up -d --build` there afterwards |

What it does:
1. Stages the server's code: `Dockerfile`, `docker-compose.yml`, `requirements.txt`, `.dockerignore`, `.env.example`, `README.md`, the Python modules and `static/`. It adds `tools/power_log.py` and `tools/boot_timing.py`, which the power-log container runs from the same image, and a `VERSION` file from `git describe`, so each session records the code that recorded it.
2. Copies it over ssh into the server folder and unpacks it there.
3. With `-Restart`, rebuilds and restarts the containers. Sessions in progress are ended and saved.

**It never copies `.env` (the passwords) or `data/` (the recordings),** and changes nothing outside the server folder. With `-Restart` it stops if the server has no `.env`.
