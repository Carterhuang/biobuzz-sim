"""BIOBUZZ web server: each browser session gets its own MuJoCo sim (the same frc_sim code the
desktop app and tests use). The server steps physics in real time and streams body poses over a
WebSocket; the browser renders with three.js and sends key state.

Access control: HTTP Basic auth on every page (SIM_USER / SIM_PASSWORD env vars, required).
After a successful Basic login the browser gets a signed, HttpOnly session cookie that the
WebSocket checks.

Env: SIM_USER, SIM_PASSWORD (required), SESSION_SECRET (optional), MAX_SESSIONS (default 3),
     IDLE_TIMEOUT_S (default 900), PORT (default 8080).
"""
import asyncio, base64, copy, hashlib, json, math, os, pathlib, secrets, sys, threading, time

import mujoco
import numpy as np
from fastapi import FastAPI, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse, Response
from fastapi.staticfiles import StaticFiles
from itsdangerous import BadSignature, SignatureExpired, TimestampSigner
from starlette.middleware.gzip import GZipMiddleware

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from frc_sim.model import load_model
from frc_sim.designs import DESIGNS, DEFAULT
from frc_sim.game import Game, Command, ALLIANCE, aim_turn
from frc_sim.match import Match, SWARM_THRESHOLD, POLLINATOR1_TIPS, POLLINATOR2_TIPS
from frc_sim.demo import DemoDriver
from frc_sim.scenarios import SCENARIOS

USER = os.environ.get("SIM_USER", "")
PASSWORD = os.environ.get("SIM_PASSWORD", "")
if not USER or not PASSWORD:
    raise SystemExit("Set SIM_USER and SIM_PASSWORD (Basic-auth login) before starting the server.")
SIGNER = TimestampSigner(os.environ.get("SESSION_SECRET") or secrets.token_hex(32))
MAX_SESSIONS = int(os.environ.get("MAX_SESSIONS", "3"))
IDLE_TIMEOUT = float(os.environ.get("IDLE_TIMEOUT_S", "900"))
COOKIE = "biobuzz_session"
STATIC = ROOT / "web/static"

# one compiled model per robot design; each session gets a deep copy (game.py edits geom flags)
BASE_MODELS = {k: load_model(design=k) for k in DESIGNS}
app = FastAPI(docs_url=None, redoc_url=None, openapi_url=None)
app.add_middleware(GZipMiddleware, minimum_size=1024)
active = {"n": 0}


def _basic_ok(header: str) -> bool:
    if not header.lower().startswith("basic "):
        return False
    try:
        user, _, pw = base64.b64decode(header[6:]).decode().partition(":")
    except Exception:
        return False
    return secrets.compare_digest(user.encode(), USER.encode()) & secrets.compare_digest(pw.encode(), PASSWORD.encode())


def _cookie_ok(value) -> bool:
    if not value:
        return False
    try:
        SIGNER.unsign(value, max_age=12 * 3600)
        return True
    except (BadSignature, SignatureExpired):
        return False


@app.middleware("http")
async def basic_auth(request: Request, call_next):
    if request.url.path == "/healthz":
        return await call_next(request)
    if not (_basic_ok(request.headers.get("authorization", "")) or _cookie_ok(request.cookies.get(COOKIE))):
        return Response("Login required", status_code=401, headers={"WWW-Authenticate": 'Basic realm="BIOBUZZ sim"'})
    resp = await call_next(request)
    if not _cookie_ok(request.cookies.get(COOKIE)):
        resp.set_cookie(COOKIE, SIGNER.sign(secrets.token_hex(8)).decode(), httponly=True, samesite="strict",
                        secure=request.url.scheme == "https" or request.headers.get("x-forwarded-proto") == "https",
                        max_age=12 * 3600)
    resp.headers["Cache-Control"] = "no-store" if request.url.path == "/" else "private, max-age=3600"
    return resp


@app.get("/healthz")
def healthz():
    return {"ok": True, "sessions": active["n"]}


# Static files may be cached for an hour, so the page (never cached) names them with a content version:
# a new deploy changes the version and browsers fetch the new script and scenes instead of reusing old ones.
ASSET_V = hashlib.sha1(b"".join(f.read_bytes() for f in sorted(STATIC.glob("*")) if f.is_file())).hexdigest()[:10]
INDEX_HTML = (STATIC / "index.html").read_text().replace('src="/static/app.js"', f'src="/static/app.js?v={ASSET_V}"')


@app.get("/")
def index():
    return Response(INDEX_HTML, media_type="text/html")


app.mount("/static", StaticFiles(directory=STATIC), name="static")


# ---------------------------------------------------------------- one simulation per websocket
class Session:
    def __init__(self, design=DEFAULT, demo=False):
        self.lock = threading.Lock()   # every touch of m/d goes through this (physics runs in worker threads)
        self.keys = {}
        self.intake_on = False
        self.scenario = None           # scripted scoring demonstration (frc_sim/scenarios.py), if one is playing
        self.set_design(design, demo)

    def set_design(self, design, demo=False):
        self.design = design if design in BASE_MODELS else DEFAULT
        self.m = copy.deepcopy(BASE_MODELS[self.design])
        self.d = mujoco.MjData(self.m)
        self.reset(demo)
        self.driver = Command(flywheel_rpm=self.game.L.get("default_rpm", 3000))
        self.best_dist = self.game.shot_geometry()[0]      # the start pose is each vendor's documented shot

    def reset(self, demo=False):
        mujoco.mj_resetData(self.m, self.d)
        self.scenario = None
        self.game = Game(self.m, self.d)
        self.match = Match(self.game)
        self.demo = DemoDriver(self.game, self.match) if demo else None
        for _ in range(200):
            self.game.step()
        if demo:
            self.match.begin()

    def action(self, name):
        with self.lock:
            self._action(name)

    def _action(self, name):
        c = self.driver
        if name == "intake":
            self.intake_on = not self.intake_on
        elif name == "autorange":
            c.auto_range = not c.auto_range
        elif name == "rpm_up":
            c.auto_range = False; c.flywheel_rpm = min(5800, c.flywheel_rpm + 100)
        elif name == "rpm_down":
            c.auto_range = False; c.flywheel_rpm = max(0, c.flywheel_rpm - 100)
        elif name == "start":
            self.reset(demo=False); self.match.begin()
        elif name == "reset":
            self.reset(demo=False)
        elif name == "demo":
            self.reset(demo=True)
        elif name.startswith("robot:") and name[6:] in BASE_MODELS and name[6:] != self.design:
            self.set_design(name[6:])
        elif name.startswith("scenario:") and name[9:] in SCENARIOS:
            self.reset(demo=False)
            self.scenario = SCENARIOS[name[9:]](self.game, self.match)

    def driver_command(self):
        k, c = self.keys, self.driver
        slow = 0.4 if k.get("shift") else 1.0
        c.forward = slow * (float(bool(k.get("w"))) - float(bool(k.get("s"))))
        c.turn = slow * 0.7 * (float(bool(k.get("a"))) - float(bool(k.get("d"))))
        c.shoot = bool(k.get("space"))
        c.intake = -1 if k.get("q") else (1 if self.intake_on else 0)
        if k.get("g"):
            _, err, _, _ = self.game.shot_geometry()
            _, w = self.game.robot_vel()
            return Command(**{**c.__dict__, "turn": aim_turn(err, w[2])})
        return c

    def advance(self, n):
        with self.lock:
            self._advance(n)

    def _advance(self, n):
        for _ in range(n):
            sc = self.scenario
            if sc is not None:
                self.game.cmd = sc.update()
                self.game.step()
                continue
            teleop = self.match.period() in ("TELEOP", "PRACTICE")
            drv = (self.demo.command() if self.demo else self.driver_command()) if teleop else None
            self.game.cmd = self.match.update(drv)
            self.game.step()

    def poses(self):
        with self.lock:
            return self._poses()

    def _poses(self):
        return np.hstack([self.d.xpos, self.d.xquat]).astype(np.float32).tobytes()

    def hud(self, rtf):
        with self.lock:
            return self._hud(rtf)

    def _hud(self, rtf):
        g, mt = self.game, self.match
        sc = mt.score()
        lh = g.launcher_hud()
        dist, err, _, _ = g.shot_geometry()
        D = g.design
        v, _ = g.robot_vel()
        rem = mt.remaining()
        rp = {c: dict(total=sc[c]["rp_total"], result=sc[c]["result"], result_rp=sc[c]["rp_result"], swarm=sc[c]["rp_swarm"],
                      swarm_points=sc[c]["swarm_points"], pollinator1=sc[c]["rp_pollinator1"], pollinator2=sc[c]["rp_pollinator2"],
                      tips=len(g.stats.tips[c])) for c in ("red", "blue")}
        return dict(type="hud", period=mt.period(), remaining=rem, red=sc["red"]["total"], blue=sc["blue"]["total"],
                    breakdown=sc["red"], rp=rp, thresholds=dict(swarm=SWARM_THRESHOLD, p1=POLLINATOR1_TIPS, p2=POLLINATOR2_TIPS), stored=len(g.stored), intake=self.intake_on,
                    design=self.design, design_label=D["label"], design_notes=D["notes"], design_source=D["source"],
                    launcher=lh["kind"], fly=round(lh.get("rpm", 0)), fly_target=round(lh.get("target", 0)),
                    wind=round(100 * lh.get("phase", 0)), best_dist=round(self.best_dist, 2),
                    ready=lh["ready"], auto_range=self.driver.auto_range,
                    dist=round(dist, 2), aim=round(math.degrees(err), 1), up="audience (-y)" if g.upward_end(ALLIANCE) < 0 else "far (+y)",
                    tips=len(g.stats.tips[ALLIANCE]), nectar_left=len(mt.reserve) - mt.nectar_entered,
                    speed=round(float(math.hypot(v[0], v[1])), 2), shots=g.stats.shots, demo=self.demo is not None,
                    rtf=round(rtf, 2), final=mt.final is not None,
                    scenario=(self.scenario.title if self.scenario else None),
                    scenario_key=next((k for k, v in SCENARIOS.items() if self.scenario and isinstance(self.scenario, v)), None),
                    caption=(self.scenario.caption if self.scenario else ""),
                    focus=(self.scenario.focus if self.scenario else None))


@app.websocket("/ws")
async def ws_endpoint(ws: WebSocket):
    if not (_cookie_ok(ws.cookies.get(COOKIE)) or _basic_ok(ws.headers.get("authorization", ""))):
        await ws.close(code=4401)
        return
    await ws.accept()
    if active["n"] >= MAX_SESSIONS:
        await ws.send_text(json.dumps(dict(type="error", message=f"Server busy: {MAX_SESSIONS} sessions already running. Try again shortly.")))
        await ws.close(code=4429)
        return
    active["n"] += 1
    sess = await asyncio.to_thread(Session, ws.query_params.get("robot", DEFAULT))
    last_input = time.monotonic()

    async def receiver():
        nonlocal last_input
        while True:
            msg = json.loads(await ws.receive_text())
            last_input = time.monotonic()
            if msg.get("type") == "keys":
                sess.keys = {k: bool(v) for k, v in msg.get("keys", {}).items()}
                if any(sess.keys.values()):
                    sess.scenario = None       # the driver takes over: stop the scripted scene
            elif msg.get("type") == "action":
                await asyncio.to_thread(sess.action, str(msg.get("name")))

    rx = asyncio.create_task(receiver())
    try:
        dt = sess.m.opt.timestep
        frame, t_wall, t_sim0 = 0, time.monotonic(), sess.d.time
        rtf_t, rtf_sim, rtf = time.monotonic(), sess.d.time, 1.0
        while not rx.done():
            now = time.monotonic()
            behind = (now - t_wall) - (sess.d.time - t_sim0)
            n = int(min(max(behind / dt, 0), 120))
            if n:
                await asyncio.to_thread(sess.advance, n)
            if behind / dt > 400:                      # server too slow: resync instead of spiralling
                t_wall, t_sim0 = time.monotonic(), sess.d.time
            await ws.send_bytes(sess.poses())
            if frame % 6 == 0:
                if now - rtf_t > 1:
                    rtf = (sess.d.time - rtf_sim) / (now - rtf_t); rtf_t, rtf_sim = now, sess.d.time
                await ws.send_text(json.dumps(sess.hud(rtf)))
            if now - last_input > IDLE_TIMEOUT:
                await ws.send_text(json.dumps(dict(type="error", message="Closed after inactivity. Reload to start again.")))
                break
            frame += 1
            await asyncio.sleep(max(0.0, 1 / 30 - (time.monotonic() - now)))
    except (WebSocketDisconnect, RuntimeError):
        pass
    finally:
        rx.cancel()
        active["n"] -= 1
        try:
            await ws.close()
        except Exception:
            pass


if __name__ == "__main__":
    import uvicorn
    uvicorn.run(app, host="0.0.0.0", port=int(os.environ.get("PORT", "8080")), proxy_headers=True, forwarded_allow_ips="*")
