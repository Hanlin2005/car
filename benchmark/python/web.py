"""The benchmark page and its small JSON API (port 8080)."""

import json
import socket
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import bench
import config

_PAGE = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Car Benchmark</title>
<style>
  body { margin: 0; background: #14160f; color: #ece7da; font: 16px/1.4 "Segoe UI", sans-serif; }
  main { max-width: 1100px; margin: 0 auto; padding: 16px; }
  h1 { font-size: 20px; margin: 0 0 4px; }
  h2 { font-size: 15px; margin: 22px 0 8px; color: #c8c2b2; }
  p.note { color: #9a947f; margin: 4px 0 10px; font-size: 14px; }
  .warn { color: #e0b03a; }
  .bad { color: #e07a4a; }
  .motors { display: grid; grid-template-columns: 1fr 1fr; gap: 12px; }
  .motor { background: #1d2016; border: 1px solid #33372a; border-radius: 8px; padding: 12px; }
  .motor h3 { margin: 0 0 8px; font-size: 15px; color: #c8c2b2; }
  .row { display: flex; align-items: center; gap: 10px; }
  .row input[type=range] { flex: 1; height: 28px; accent-color: #e0b03a; }
  input[type=number] { width: 86px; font: inherit; font-size: 20px; padding: 6px 8px; text-align: right;
                       color: #ece7da; background: #0b0c08; border: 1px solid #5e654c; border-radius: 6px; }
  input[type=number]:disabled, input[type=range]:disabled { opacity: 0.45; }
  .pct { font-size: 20px; color: #c8c2b2; }
  label.check { display: flex; gap: 8px; align-items: center; margin: 10px 0 0; color: #c8c2b2; }
  label.check input { width: 18px; height: 18px; accent-color: #e0b03a; }
  .opts { display: flex; gap: 18px; flex-wrap: wrap; margin-top: 10px; color: #c8c2b2; font-size: 14px; }
  .opts input[type=number] { width: 80px; font-size: 16px; padding: 3px 6px; }
  .bar { display: flex; gap: 10px; margin: 14px 0 6px; }
  .bar button { flex: 1; height: 72px; font-size: 26px; font-weight: 700; color: #ece7da; border-radius: 10px; cursor: pointer; }
  #go { background: #2f5a1e; border: 2px solid #5f9a3c; }
  #stop { background: #6a1f17; border: 2px solid #b04a3a; }
  button:disabled { opacity: 0.4; cursor: default; }
  .live { display: grid; grid-template-columns: repeat(4, 1fr); gap: 10px; margin-top: 8px; }
  .live div { background: #1d2016; border: 1px solid #33372a; border-radius: 8px; padding: 8px 10px; }
  .live b { display: block; font-size: 24px; font-variant-numeric: tabular-nums; }
  .live span { color: #9a947f; font-size: 13px; }
  #status { font-size: 18px; margin: 6px 0; }
  table { width: 100%; border-collapse: collapse; font-size: 13px; font-variant-numeric: tabular-nums; }
  th, td { padding: 4px 6px; border-bottom: 1px solid #2a2d20; text-align: right; white-space: nowrap; }
  th { color: #c8c2b2; font-weight: 600; position: sticky; top: 0; background: #14160f; }
  th:first-child, td:first-child { text-align: left; }
  .scroll { overflow-x: auto; }
  td input { width: 74px; font: inherit; font-size: 14px; padding: 2px 4px; text-align: right;
             color: #ece7da; background: #0b0c08; border: 1px solid #5e654c; border-radius: 4px; }
  td button { font: inherit; font-size: 12px; color: #ece7da; background: #26291e; border: 1px solid #5e654c;
              border-radius: 4px; cursor: pointer; }
  .tools { display: flex; gap: 8px; margin: 10px 0; }
  .tools button, .tools a { font: inherit; font-size: 14px; color: #ece7da; background: #26291e; border: 1px solid #5e654c;
                            border-radius: 6px; padding: 6px 12px; cursor: pointer; text-decoration: none; }
  pre { background: #0b0c08; border: 1px solid #33372a; border-radius: 6px; padding: 8px; font-size: 13px;
        white-space: pre-wrap; margin: 0; color: #9fd77a; }
  @media (max-width: 700px) { .motors { grid-template-columns: 1fr; } .live { grid-template-columns: 1fr 1fr; } }
</style>
</head>
<body>
<main>
  <h1>Car Benchmark</h1>
  <p class="note warn">The car drives as soon as you press Go. Keep the track clear. Stop = the red button, or press Space. If this page is closed or loses the car, the run stops by itself.</p>

  <div class="motors">
    <div class="motor">
      <h3>Left motor (PWM %)</h3>
      <div class="row">
        <input id="left-range" type="range" min="0" max="100" step="0.5" value="50">
        <input id="left-num" type="number" min="0" max="100" step="0.5" value="50" inputmode="decimal">
        <span class="pct">%</span>
      </div>
    </div>
    <div class="motor">
      <h3>Right motor (PWM %)</h3>
      <div class="row">
        <input id="right-range" type="range" min="0" max="100" step="0.5" value="50">
        <input id="right-num" type="number" min="0" max="100" step="0.5" value="50" inputmode="decimal">
        <span class="pct">%</span>
      </div>
    </div>
  </div>
  <label class="check"><input id="link" type="checkbox"> Link: the right motor follows the left</label>
  <div class="opts">
    <label>Auto-stop after <input id="max-time" type="number" min="0.2" max="60" step="0.5" value="10"> s</label>
    <label>PWM style <select id="style"><option value="slow">slow decay (as the car app)</option><option value="fast">fast decay (PWM on the other pin)</option></select></label>
    <label>PWM frequency <select id="freq"><option value="500">500 Hz (analogWrite, as the car app)</option><option value="20000">20 kHz (timer set directly)</option></select></label>
    <label>Auto-stop at encoder distance <input id="stop-cm" type="number" min="0" max="1000" step="5" placeholder="off"> cm (optional)</label>
  </div>

  <div class="bar">
    <button id="go" type="button">GO</button>
    <button id="stop" type="button">STOP</button>
  </div>
  <div id="status">Connecting…</div>

  <div class="live">
    <div><b id="t">0.00 s</b><span>run time (Go to Stop, timed on the chip)</span></div>
    <div><b id="dist">0 / 0</b><span>encoder distance L / R (cm)</span></div>
    <div><b id="speed">0 / 0</b><span>encoder speed L / R (cm/s)</span></div>
    <div><b id="enc">0 / 0</b><span>encoder cm per tick (nominal)</span></div>
  </div>

  <h2>Runs</h2>
  <p class="note">Each Go resets the encoder counters. After a run, measure how far the car really went (start position to where it stopped) and type it into "Real cm". Stopped column: counted while the motors were on. Final: after the car rolled to a halt. Slip = real distance / encoder distance (final).</p>
  <div class="tools">
    <a href="/runs.csv" download="benchmark-runs.csv">Download CSV</a>
    <button id="clear" type="button">Clear all runs</button>
  </div>
  <div class="scroll"><table>
    <thead><tr>
      <th>#</th><th>PWM L / R</th><th>Time (s)</th><th>Enc cm at stop L / R</th><th>Enc cm final L / R</th>
      <th>Enc speed L / R</th><th>Real cm</th><th>Real / time</th><th>Slip L / R</th><th>Real speed</th>
      <th>cm per tick L / R</th><th>Battery V</th><th>Style</th><th>Ended by</th><th></th>
    </tr></thead>
    <tbody id="rows"></tbody>
  </table></div>

  <h2>Lines fitted to the runs</h2>
  <pre id="fit">Make at least 3 runs at different PWM values.</pre>
  <p class="note">Speed against PWM is only a straight line above the PWM where the wheels start turning (about 15% here), so fit runs above that and do not extrapolate below the lowest PWM you tried.</p>
</main>
<script>
const $ = (id) => document.getElementById(id);
const leftRange = $("left-range"), leftNum = $("left-num"), rightRange = $("right-range"), rightNum = $("right-num");
const link = $("link"), maxTime = $("max-time"), stopCm = $("stop-cm");
let state = null, lastRows = "";

function clamp(v) { v = Number(v); if (!isFinite(v)) return 0; return Math.max(0, Math.min(100, v)); }
function setSide(side, v) {
  v = clamp(v);
  (side === "left" ? leftRange : rightRange).value = v;
  (side === "left" ? leftNum : rightNum).value = v;
  localStorage.setItem("bench_" + side, String(v));
}
function onChange(side, v) {
  setSide(side, v);
  if (side === "left" && link.checked) setSide("right", v);
}
leftRange.addEventListener("input", () => onChange("left", leftRange.value));
leftNum.addEventListener("input", () => { if (leftNum.value !== "") onChange("left", leftNum.value); });
leftNum.addEventListener("blur", () => onChange("left", leftNum.value));
rightRange.addEventListener("input", () => onChange("right", rightRange.value));
rightNum.addEventListener("input", () => { if (rightNum.value !== "") onChange("right", rightNum.value); });
rightNum.addEventListener("blur", () => onChange("right", rightNum.value));
link.addEventListener("change", () => { localStorage.setItem("bench_link", link.checked ? "1" : "0"); if (link.checked) setSide("right", leftNum.value); });
for (const side of ["left", "right"]) { const s = localStorage.getItem("bench_" + side); if (s !== null) setSide(side, s); }
link.checked = localStorage.getItem("bench_link") === "1";
const savedMax = localStorage.getItem("bench_max"); if (savedMax) maxTime.value = savedMax;
maxTime.addEventListener("change", () => localStorage.setItem("bench_max", maxTime.value));

async function api(path, body) {
  const res = await fetch(path, body === undefined ? {} : {
    method: "POST", headers: {"Content-Type": "application/json"}, body: JSON.stringify(body)});
  return res.json();
}

async function go() {
  const r = await api("/go", {left: clamp(leftNum.value), right: clamp(rightNum.value),
                              max_time: maxTime.value, stop_cm: stopCm.value, fast: $("style").value === "fast", hf: $("freq").value === "20000"});
  if (r.error) $("status").innerHTML = '<span class="bad">' + r.error + '</span>';
}
async function stop() { await api("/stop", {}); }
$("go").addEventListener("click", go);
$("stop").addEventListener("click", stop);
document.addEventListener("keydown", (e) => {
  if (e.code === "Space" && !(e.target.tagName === "INPUT" && e.target.type === "number")) { e.preventDefault(); stop(); }
  if (e.code === "Escape") stop();
});
$("clear").addEventListener("click", async () => { if (confirm("Delete all runs?")) await api("/clear", {}); });

const f = (v, n) => (v === null || v === undefined) ? "–" : Number(v).toFixed(n);
function rowHtml(r) {
  return "<tr data-id='" + r.id + "'>" +
    "<td>" + r.id + "</td>" +
    "<td>" + f(r.left_pct, 1) + " / " + f(r.right_pct, 1) + "</td>" +
    "<td>" + f(r.time_s, 3) + "</td>" +
    "<td>" + f(r.enc_run_l, 1) + " / " + f(r.enc_run_r, 1) + "</td>" +
    "<td>" + f(r.enc_final_l, 1) + " / " + f(r.enc_final_r, 1) + "</td>" +
    "<td>" + f(r.enc_speed_l, 1) + " / " + f(r.enc_speed_r, 1) + "</td>" +
    "<td><input class='real' type='number' step='0.1' inputmode='decimal' value='" + (r.real_cm === null ? "" : r.real_cm) + "' placeholder='cm'></td>" +
    "<td>" + f(r.real_over_time, 1) + "</td>" +
    "<td>" + f(r.slip_l, 3) + " / " + f(r.slip_r, 3) + "</td>" +
    "<td><b>" + f(r.real_speed, 1) + "</b></td>" +
    "<td>" + f(r.cm_per_tick_l, 4) + " / " + f(r.cm_per_tick_r, 4) + "</td>" +
    "<td><input class='batt' type='number' step='0.1' inputmode='decimal' value='" + (r.battery_v === null ? "" : r.battery_v) + "' placeholder='V'></td>" +
    "<td>" + r.style + "</td>" +
    "<td>" + r.ended_by + "</td>" +
    "<td><button class='del'>delete</button></td></tr>";
}
function renderRows(runs) {
  const html = runs.slice().reverse().map(rowHtml).join("");
  if (html === lastRows) return;
  const a = document.activeElement;
  if (a && a.tagName === "INPUT" && a.closest("#rows")) return;   // do not disturb typing
  lastRows = html;
  $("rows").innerHTML = html;
}
$("rows").addEventListener("change", async (e) => {
  const tr = e.target.closest("tr"); if (!tr) return;
  const id = Number(tr.dataset.id);
  if (e.target.classList.contains("real")) await api("/real", {id: id, cm: e.target.value});
  if (e.target.classList.contains("batt")) await api("/battery", {id: id, volts: e.target.value});
  lastRows = "";
});
$("rows").addEventListener("click", async (e) => {
  if (e.target.classList.contains("del")) { await api("/delete", {id: Number(e.target.closest("tr").dataset.id)}); lastRows = ""; }
});

function fit(xs, ys) {
  const n = xs.length; if (n < 3) return null;
  const mx = xs.reduce((a, b) => a + b, 0) / n, my = ys.reduce((a, b) => a + b, 0) / n;
  let sxx = 0, sxy = 0, syy = 0;
  for (let i = 0; i < n; i++) { sxx += (xs[i] - mx) ** 2; sxy += (xs[i] - mx) * (ys[i] - my); syy += (ys[i] - my) ** 2; }
  if (sxx === 0) return null;
  const slope = sxy / sxx, icpt = my - slope * mx;
  return {slope: slope, icpt: icpt, r2: syy === 0 ? 1 : (sxy * sxy) / (sxx * syy), n: n};
}
function line(name, fr, unit) {
  if (!fr) return name + ": needs at least 3 runs at different PWM values";
  const zero = fr.slope !== 0 ? -fr.icpt / fr.slope : NaN;
  return name + ": " + unit + " = " + fr.slope.toFixed(3) + " x PWM% " + (fr.icpt < 0 ? "- " : "+ ") + Math.abs(fr.icpt).toFixed(2) +
         "   (R2 " + fr.r2.toFixed(3) + ", " + fr.n + " runs" + (isFinite(zero) ? ", reaches 0 at " + zero.toFixed(1) + "%" : "") + ")";
}
function renderFit(runs) {
  const L = runs.filter((r) => r.enc_speed_l !== null && r.left_pct > 0);
  const R = runs.filter((r) => r.enc_speed_r !== null && r.right_pct > 0);
  const real = runs.filter((r) => r.real_speed !== null);
  const lines = [
    line("PWM to encoder speed, left ", fit(L.map((r) => r.left_pct), L.map((r) => r.enc_speed_l)), "cm/s"),
    line("PWM to encoder speed, right", fit(R.map((r) => r.right_pct), R.map((r) => r.enc_speed_r)), "cm/s"),
    line("PWM to real speed (mean of L, R)", fit(real.map((r) => 0.5 * (r.left_pct + r.right_pct)), real.map((r) => r.real_speed)), "cm/s"),
  ];
  const slips = runs.filter((r) => r.slip !== null).map((r) => r.slip);
  if (slips.length) {
    const m = slips.reduce((a, b) => a + b, 0) / slips.length;
    const sd = Math.sqrt(slips.reduce((a, b) => a + (b - m) ** 2, 0) / slips.length);
    lines.push("Slip factor (real / encoder distance): mean " + m.toFixed(3) + ", sd " + sd.toFixed(3) + " over " + slips.length + " runs");
    lines.push("  -> effective cm per tick = " + (m * state.cm_per_tick).toFixed(4) + " (nominal " + state.cm_per_tick + ")");
  }
  $("fit").textContent = lines.join("\n");
}

async function refresh() {
  try {
    state = await api("/state");
  } catch (e) {
    $("status").innerHTML = '<span class="bad">No connection to the car</span>';
    return;
  }
  const running = state.running;
  const labels = {idle: "Ready", starting: "Starting…", running: "RUNNING", settling: "Stopped, waiting for the car to roll to a halt…"};
  let s = state.mcu ? labels[state.phase] : '<span class="bad">The microcontroller is not answering</span>';
  if (state.note) s += ' <span class="bad">' + state.note + "</span>";
  $("status").innerHTML = s;
  $("go").disabled = running || state.phase === "settling" || !state.mcu;
  for (const el of [leftRange, leftNum, rightRange, rightNum, link, maxTime, stopCm, $("style"), $("freq")]) el.disabled = running;
  $("t").textContent = state.elapsed_s.toFixed(2) + " s";
  $("dist").textContent = state.left_cm.toFixed(1) + " / " + state.right_cm.toFixed(1);
  $("speed").textContent = state.speed_left.toFixed(1) + " / " + state.speed_right.toFixed(1);
  $("enc").textContent = state.cm_per_tick;
  renderRows(state.runs);
  renderFit(state.runs);
}
setInterval(refresh, 150);
refresh();
</script>
</body>
</html>
"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass

    def _send(self, code, body, content_type, extra=None):
        data = body if isinstance(body, bytes) else body.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        for k, v in (extra or {}).items():
            self.send_header(k, v)
        self.end_headers()
        self.wfile.write(data)

    def _json(self, code, obj):
        self._send(code, json.dumps(obj), "application/json")

    def _body(self):
        n = int(self.headers.get("Content-Length") or 0)
        return json.loads(self.rfile.read(n) or b"{}")

    def do_GET(self):
        path = self.path.split("?", 1)[0]
        try:
            if path in ("/", "/index.html"):
                self._send(200, _PAGE, "text/html; charset=utf-8")
            elif path == "/state":
                bench.touch()
                self._json(200, bench.state())
            elif path == "/runs.csv":
                self._send(200, bench.csv_text(), "text/csv; charset=utf-8",
                           {"Content-Disposition": "attachment; filename=benchmark-runs.csv"})
            else:
                self._send(404, "Not found\n", "text/plain")
        except (BrokenPipeError, ConnectionResetError):
            pass

    def do_POST(self):
        path = self.path.split("?", 1)[0]
        try:
            body = self._body()
            bench.touch()
            if path == "/go":
                bench.go(body.get("left"), body.get("right"), body.get("max_time"), body.get("stop_cm"), bool(body.get("fast")), bool(body.get("hf")))
                self._json(200, {"ok": True})
            elif path == "/stop":
                bench.stop("stop")
                self._json(200, {"ok": True})
            elif path == "/real":
                self._json(200, {"ok": bench.set_real(body.get("id"), body.get("cm"))})
            elif path == "/battery":
                self._json(200, {"ok": bench.set_battery(body.get("id"), body.get("volts"))})
            elif path == "/delete":
                bench.delete(body.get("id"))
                self._json(200, {"ok": True})
            elif path == "/clear":
                bench.clear()
                self._json(200, {"ok": True})
            else:
                self._send(404, "Not found\n", "text/plain")
        except (ValueError, TypeError, json.JSONDecodeError) as exc:
            self._json(400, {"error": str(exc)})
        except (BrokenPipeError, ConnectionResetError):
            pass


def serve():
    server = ThreadingHTTPServer(("0.0.0.0", config.WEB_PORT), Handler)
    try:
        ip = socket.gethostbyname(socket.gethostname())
    except OSError:
        ip = "<uno>"
    print(f"Car Benchmark page: http://car.local:{config.WEB_PORT}  (or http://{ip}:{config.WEB_PORT})")
    server.serve_forever()
