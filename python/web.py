"""The car's web page. Open http://10.194.91.71:8080 on your computer.

Pick a mode, press Run, press Stop. Video is a stream of JPEGs from the
Media Carrier camera with the lane detection drawn on it. In manual driving, holding a
direction sends wheel speeds; letting go, or losing the page, stops the car.
Self-driving modes stop if the page goes away (modes.py watchdog).
"""

import json
import socket
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import car_link
import config
import hardware
import lanepath
import modes
import rowcal
import vision
from tuning import TUNE_GROUPS, TUNE_SPEC, save as save_tuning

_command = {"left": 0.0, "right": 0.0, "blocked": False}

_PAGE = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Car</title>
<style>
  body { margin: 0; background: #14160f; color: #ece7da;
         font: 16px/1.4 "Segoe UI", sans-serif; }
  main { max-width: 1500px; margin: 0 auto; padding: 16px; }
  /* Everything but the views stays in a narrower column. */
  main > *:not(.views) { max-width: 760px; margin-left: auto; margin-right: auto; }
  .views { display: grid; grid-template-columns: 21fr 10fr 15fr; gap: 12px; align-items: start; }
  .views .floor { position: relative; background: #000; }
  .views .floor img { display: block; width: 100%; height: auto; image-rendering: pixelated; }
  .views .floor .cap { position: absolute; left: 6px; top: 4px; margin: 0; font-size: 12px;
                       color: #c8c2b2; text-shadow: 0 0 3px #000; pointer-events: none; }
  /* Run and Stop sit beside the two views, so the page never has to be scrolled to start the car. */
  .runcol { display: flex; flex-direction: column; gap: 8px; position: sticky; top: 8px;
            grid-column: 3; grid-row: 1 / span 2;
            max-height: calc(100vh - 16px); overflow-y: auto; }
  .scene { grid-column: 1 / span 2; min-width: 0; }
  .scene-panes { display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 10px; }
  .scene canvas { display: block; box-sizing: border-box; width: 100%; height: min(33vh, 320px);
                  object-fit: contain; border: 1px solid #35414b;
                  border-radius: 10px; background: #10171e; }
  #scene-status:empty { display: none; }
  .tracking { position: relative; }
  .tracking img { display: block; box-sizing: border-box; width: 100%; height: min(33vh, 320px);
                  object-fit: contain; border: 1px solid #35414b; border-radius: 10px; background: #1c1c1c; }
  .tracking button { position: absolute; right: 6px; bottom: 6px; width: auto; height: auto; min-height: 0;
                     margin: 0; padding: 3px 8px; font-size: 12px; line-height: 1.4; }
  .runcol > * { flex-shrink: 0; }
  .opt { padding: 8px 10px 10px; background: #181b12; border: 1px solid #3a3d2e; border-radius: 8px; }
  .opt h3 { margin: 0 0 4px; font-size: 14px; font-weight: 600; color: #c8c2b2; }
  .opt .note, .opt .hint { font-size: 12px; }
  .opt details, details.opt { margin-top: 0; }
  .opt label.speed span { min-width: 56px; text-align: right; }
  .opt .pad { max-width: 240px; margin: 10px auto; }
  .opt .pad button { height: 48px; font-size: 14px; }
  .opt #rowcal table, #rowcal.opt table { font-size: 12px; }
  .opt h2 { font-size: 13px; margin: 12px 0 6px; }
  .runcol .runbar button { height: 64px; font-size: 20px; }
  .runcol #state { margin: 0; font-size: 13px; }
  #livebox { margin: 0; padding: 8px; background: #0d0f09; border: 1px solid #3a3d2e; border-radius: 6px;
             font: 12px/1.45 ui-monospace, Menlo, Consolas, monospace; color: #9fd77a; white-space: pre; overflow-x: auto; }
  #livebox .bad { color: #e07a4a; }
  @media (max-width: 760px) {
    .views { grid-template-columns: 1fr; }
    .scene canvas, .tracking img { height: min(24vh, 200px); }
    .scene { grid-column: auto; }
    .runcol { order: -1; position: static; grid-column: auto; grid-row: auto; }
  }
  .info { margin-top: 4px; }
  select { font: inherit; font-size: 15px; color: #ece7da; background: #26291e; border: 1px solid #5e654c;
           border-radius: 6px; padding: 8px 10px; }
  .tunerow { display: flex; gap: 8px; align-items: center; margin: 5px 0; }
  .tunerow span.name { flex: 1; font-size: 13px; }
  .tunerow input { width: 84px; }
  .modepick { display: flex; flex-direction: column; gap: 4px; font-size: 13px; color: #9a947f; }
  .modepick select { width: 100%; box-sizing: border-box; }
  label.overlaypick { margin: 6px 0 0; font-size: 13px; color: #9a947f; }
  .runcol #help { margin: 0; min-height: 0; font-size: 12px; color: #9a947f; }
  .runcol #help:empty { display: none; }
  .runcol #detail { margin: 0; min-height: 0; }
  /* The old "Selected: ..." line only shows when something is wrong (connection lost, run error). */
  #state:not(.bad) { display: none; }
  /* Steering sits on the video, near its bottom edge. */
  .steerbox { position: absolute; left: 50%; bottom: 8px; transform: translateX(-50%); width: min(78%, 340px);
              display: flex; align-items: center; gap: 8px; padding: 5px 10px; border-radius: 8px;
              background: rgba(20, 22, 15, 0.72); pointer-events: none; }
  .steerbox .arrow { font-size: 20px; color: #6a6e5c; transition: color 0.1s; }
  .steerbox .gauge { position: relative; flex: 1; height: 12px; background: #3a3d2e; border-radius: 6px; overflow: hidden; }
  .steerbox .gauge .fill { position: absolute; top: 0; bottom: 0; width: 0; }
  .steerbox .gauge .mid { position: absolute; left: 50%; top: 0; bottom: 0; width: 2px; margin-left: -1px; background: #ece7da; }
  #steer-l.on { color: #00c8ff; }
  #steer-r.on { color: #ffa500; }
  #steer-text { font-size: 12px; color: #ece7da; min-width: 8.5em; text-align: right; }
  h2 { font-size: 15px; font-weight: 600; margin: 18px 0 8px; color: #c8c2b2; }
  .view { position: relative; background: #000; }
  .lanebtn { position: absolute; top: 50%; transform: translateY(-50%); height: 96px; width: 58px;
             padding: 0; display: flex; flex-direction: column; align-items: center; justify-content: center;
             gap: 4px; font-size: 22px; line-height: 1; background: rgba(38, 41, 30, 0.82);
             border: 2px solid #e0b03a; color: #ece7da; border-radius: 10px; }
  .lanebtn span { font-size: 12px; font-weight: 600; }
  .lanebtn.left { left: 6px; }
  .lanebtn.right { right: 6px; }
  .lanebtn:disabled { opacity: 0.35; border-color: #777; }
  .lanebtn.busy { border-color: #5bd1ff; }
  .view img { display: block; width: 100%; aspect-ratio: 4 / 3;
              object-fit: contain; background: #000; }
  .novideo { position: absolute; inset: 0; display: flex; align-items: center;
             justify-content: center; margin: 0; padding: 16px; text-align: center;
             color: #c8c2b2; }
  .hidden { display: none !important; }
  .lanebar { display: flex; align-items: center; gap: 10px; margin: 10px 0 0; }
  .lanebar .title { color: #c8c2b2; font-size: 15px; font-weight: 600; }
  .lanes3 { display: flex; flex: 1; max-width: 320px; height: 34px;
            border-radius: 6px; overflow: hidden; background: #26291e; }
  .lanes3 .tape { width: 5px; flex: none; }
  .lanes3 .tape.red { background: #d23b2a; }
  .lanes3 .tape.yellow { background: #e0b03a; }
  .lanes3 .cell { flex: 1; display: flex; align-items: center; justify-content: center;
                  font-size: 13px; color: #9a947f; }
  .lanes3 .cell.here { background: #3d5a1e; color: #ece7da; font-weight: 600; }
  .lanes3 .cell.here.unsure { background: #4d4a1e; }
  .lanes3 .cell.blocked { box-shadow: inset 0 0 0 2px #ff7a1a; }
  .lanes3 .cell.blocked::after { content: " \25A0"; color: #ff7a1a; }
  #lane-text { color: #c8c2b2; font-size: 14px; min-width: 7em; }
  details { margin: 12px 0 0; }
  summary { cursor: pointer; color: #c8c2b2; font-weight: 600; font-size: 15px; }
  #color-preview[hidden] { display: none; }
  img.birdseye { display: block; margin: 8px auto 0; max-width: 100%; height: auto;
                 image-rendering: pixelated; background: #000; }
  #help { color: #c8c2b2; margin: 10px 0 4px; min-height: 2.8em; font-size: 14px; }
  #help.warn { color: #e0b03a; }
  .runbar { display: flex; flex-direction: row; gap: 8px; }
  .runbar button { flex: 1; height: 56px; font-size: 18px; font-weight: 600; }
  #run { background: #2f5a1e; border-color: #5f9a3c; }
  #halt { background: #6a1f17; border-color: #b04a3a; }
  #state { margin: 10px 0; color: #c8c2b2; }
  #stage { font: 600 17px/1.3 system-ui, sans-serif; color: #ffd166; margin: 6px 0; }
  #stage.turning { background: #ffd166; color: #14160f; font-size: 22px; padding: 10px 12px; border-radius: 10px; }
  #stage.turning small { color: #14160f; }
  #stage small { display: block; font: 13px/1.4 ui-monospace, Menlo, Consolas, monospace; color: #9fd77a; }
  #detail, #sensors { font: 13px/1.4 ui-monospace, Menlo, Consolas, monospace; color: #9fd77a;
            min-height: 1.4em; margin: 0 0 8px; }
  #link.bad, #state.bad { color: #e07a4a; }
  label.speed { display: flex; gap: 12px; align-items: center; }
  label.speed input { flex: 1; }
  label.check { display: flex; gap: 10px; align-items: center; margin: 12px 0 0; }
  label.check input { width: 20px; height: 20px; accent-color: #e0b03a; }
  label.check span.state { margin-left: auto; color: #c8c2b2; }
  p.note { color: #9a947f; margin: 4px 0 0; font-size: 14px; }
  .pad { display: grid; grid-template-columns: 1fr 1fr 1fr; gap: 8px;
         max-width: 300px; margin: 16px auto; }
  button { height: 64px; font: inherit; font-size: 16px; color: inherit;
           background: #26291e; border: 1px solid #5e654c; border-radius: 8px;
           cursor: pointer; }
  button:disabled { opacity: 0.4; cursor: default; }
  .pad button.held, .pad button:active { background: #e0b03a; color: #1c1708; }
  p.hint { color: #9a947f; margin: 0; text-align: center; }
  #log { background: #0b0c08; border: 1px solid #33372a; border-radius: 6px;
         height: 220px; overflow-y: auto; margin: 0; padding: 8px;
         font: 12px/1.35 ui-monospace, Menlo, Consolas, monospace; white-space: pre-wrap; }
  .rowline { position: absolute; left: 0; right: 0; height: 0; border-top: 2px solid #ff3bd0; z-index: 6;
             cursor: ns-resize; touch-action: none; }
  .rowline::before { content: ""; position: absolute; left: 0; right: 0; top: -12px; height: 24px; }
  .rowline span { position: absolute; left: 6px; top: -22px; background: rgba(20,22,15,0.85); color: #ff9bea;
                  padding: 1px 6px; border-radius: 4px; font: 13px ui-monospace, Menlo, monospace; pointer-events: none; }
  .rowtick { position: absolute; right: 0; height: 0; border-top: 1px solid rgba(255,255,255,0.35); width: 34px;
             z-index: 5; pointer-events: none; }
  .rowtick span { position: absolute; right: 2px; top: -14px; color: #c8c2b2; font: 11px ui-monospace, Menlo, monospace;
                  text-shadow: 0 0 3px #000; }
  #rowcal table { width: 100%; border-collapse: collapse; font: 13px ui-monospace, Menlo, monospace; margin-top: 8px; }
  #rowcal td, #rowcal th { padding: 3px 6px; text-align: right; border-bottom: 1px solid #2a2d20; }
  #rowcal th:first-child, #rowcal td:first-child { text-align: left; }
  #rowcal input[type=number] { width: 90px; font: inherit; padding: 4px 6px; color: #ece7da; background: #0b0c08;
                               border: 1px solid #5e654c; border-radius: 4px; }
  #rowcal button { height: auto; font-size: 14px; padding: 4px 10px; }
  #rowcal .rowtools { display: flex; gap: 8px; align-items: center; flex-wrap: wrap; margin: 6px 0; }
</style>
</head>
<body>
<main>
  <div class="views">
  <div class="view">
    <img id="video" src="/stream.mjpg" alt="Camera">
    <div id="rowticks"></div>
    <div id="rowline" class="rowline hidden"><span id="rowlabel"></span></div>
    <p id="novideo" class="novideo">No camera frame yet. Check the camera ribbon cable on the Media Carrier.</p>
    <button type="button" id="lane-left" class="lanebtn left hidden" disabled title="Merge left">&#9664;<span>Left</span></button>
    <button type="button" id="lane-right" class="lanebtn right hidden" disabled title="Merge right"><span>Right</span>&#9654;</button>
    <div class="steerbox" id="steer-bar" aria-label="Which way the car is correcting">
      <span class="arrow" id="steer-l">&#9664;</span>
      <div class="gauge"><div class="fill" id="steer-fill"></div><div class="mid"></div></div>
      <span class="arrow" id="steer-r">&#9654;</span>
      <span id="steer-text">not driving</span>
    </div>
  </div>
  <div class="floor">
    <img id="birdseye" src="/birdseye.mjpg" alt="Top-down view of the floor ahead">
  </div>
  <div class="runcol">
    <div class="runbar">
      <button type="button" id="run">Run</button>
      <button type="button" id="halt">Stop</button>
    </div>
    <p id="state">Connecting…</p>
    <label class="modepick">Mode
      <select id="mode-select"></select>
    </label>
    <label class="check overlaypick">
      <input id="show-lanes" type="checkbox" checked>
      Detected lines on the video
    </label>
    <p id="help"></p>
    <p id="detail"></p>
    <p id="stage"></p>
    <pre id="livebox">Waiting for the car...</pre>

    <div class="opt" data-modes="drive merge_test">
      <h3>Lane following</h3>
      <div id="lanes" class="hidden">
        <p class="note">Merge with the Left / Right buttons on the video. A greyed button means that lane is not in view, not clear, or the car is already at that edge. Each change prints its time, heading, overshoot and a verdict below.</p>
      </div>
      <p class="note">Settings, by group. Click a group to open it. Changes apply immediately and are saved on the Pi.</p>
      <div id="tune"></div>
    </div>

    <div class="opt" data-modes="merge_test">
      <h3>Merge test</h3>
      <p class="note">Press Run with the car centred in a lane. Direction is the first change.</p>
      <label class="check"><input type="radio" name="merge-dir" value="left"> Left</label>
      <label class="check"><input type="radio" name="merge-dir" value="right"> Right</label>
      <label class="check"><input id="merge-back" type="checkbox"> Out and back</label>
      <label class="check"><input id="merge-stop" type="checkbox"> Stop when the merge is declared done (measure the car on the floor)</label>
    </div>

    <div class="opt" data-modes="drive merge_test">
      <h3>Vision control</h3>
      <label class="check">
        <input id="vision" type="checkbox" checked>
        Vision control
        <span id="vision-label" class="state">On</span>
      </label>
      <label class="speed">Strength
        <input id="vision-gain" type="range" min="0" max="1.5" step="0.05" value="1.0">
        <span id="vision-gain-label">1.0×</span>
      </label>
      <p class="note">1.0 is normal strength. Lower if it zigzags; raise only if it under-steers. Off drives straight and ignores the lane lines.</p>
    </div>

    <div class="opt" data-modes="drive merge_test">
      <h3>Merge</h3>
      <label class="speed">Merge
        <input id="merge" type="range" min="0.5" max="3.0" step="0.1" value="1.0">
        <span id="merge-label">1.0×</span>
      </label>
      <p class="note">At 1.0× the requested crossing distance is 80 cm. For an obstacle pass, the planner uses the measured gap to shorten the curve.</p>
    </div>

    <div class="opt" data-modes="drive merge_test">
      <h3>Lane-following duty</h3>
      <label class="speed">Duty
        <input id="base-duty" type="range" min="0" max="100" step="1" value="60">
        <span id="base-duty-label">60 %</span>
      </label>
      <p class="note">Lane following has no speed: this is the duty cycle (PWM percent) both wheels share. A PID widens the difference between the two wheels' duty, in proportion to the error, until the turn rate the BNO085 gyro measures equals the turn rate the path planning wants. A close obstacle uses half of it. At 0, lane following runs but the wheels stay still ("observe"): push the car by hand along the lane and watch the aim point on the video.</p>
    </div>

    <div class="opt" data-modes="web">
      <h3>Driving speed</h3>
      <label class="speed">Speed
        <input id="speed" type="range" min="0" max="75" step="1" value="30">
        <span id="speed-label">30 cm/s</span>
      </label>
      <p class="note">Manual driving uses this speed.</p>
    </div>

    <div class="opt" data-modes="one_motor">
      <h3>Single motor</h3>
      <p class="note">Press Run to hold one wheel at this duty until Stop. Raw PWM: the sketch's speed control and duty floors are bypassed.</p>
      <label class="check"><input type="radio" name="om-wheel" value="left"> Left wheel</label>
      <label class="check"><input type="radio" name="om-wheel" value="right" checked> Right wheel</label>
      <label class="check"><input type="radio" name="om-dir" value="forward" checked> Forward</label>
      <label class="check"><input type="radio" name="om-dir" value="back"> Back</label>
      <label class="speed">Duty
        <input id="om-duty" type="range" min="0" max="100" step="1" value="60">
        <span id="om-duty-label">60 %</span>
      </label>
    </div>

    <div class="opt" data-modes="drive merge_test web straight_test duty_test motor1_test motor2_test">
      <h3>Speed regulation</h3>
      <label class="check">
        <input id="speed-control" type="checkbox">
        Regulate average wheel speed
        <span id="speed-control-label" class="state">Off</span>
      </label>
      <p class="note">For speed commands, encoder readings adjust both motors equally to regulate average speed.</p>
    </div>

    <div class="opt" data-modes="web" id="manual">
      <h3>Manual driving</h3>
      <p id="link"></p>
      <label class="speed">Correction
        <input id="correction" type="range" min="-100" max="100" step="1" value="0">
        <span id="correction-label">Off</span>
      </label>
      <label class="check">
        <input id="straight-hold" type="checkbox">
        Keep straight using the gyro
        <span id="straight-hold-label" class="state">Off</span>
      </label>
      <p class="note">Corrects unwanted rotation while driving straight. Steering input overrides it.</p>
      <div class="pad">
        <span></span>
        <button type="button" data-dir="forward">Forward</button>
        <span></span>
        <button type="button" data-dir="left">Left</button>
        <button type="button" id="stop">Stop</button>
        <button type="button" data-dir="right">Right</button>
        <span></span>
        <button type="button" data-dir="back">Back</button>
        <span></span>
      </div>
      <p class="hint">Hold a button, or hold WASD / the arrow keys. Releasing stops the car.
        Left/Right alone spins in place (one wheel forward, one reverse). Hold Forward with Left/Right to pivot while rolling.</p>

      <h3>Breakaway / PWM test</h3>
      <p class="note">Raw motor power with no speed control. Pick a wheel, set the duty, and hold Spin.
        Raise the slider from a full stop until that wheel just starts to turn. Do this on the foam
        for the real breakaway number; in the air is fine for checking a motor. The code is the same either way.</p>
      <label class="speed">Wheel
        <select id="break-wheel">
          <option value="left">Left</option>
          <option value="right">Right</option>
          <option value="both">Both</option>
        </select>
      </label>
      <label class="speed">Duty
        <input id="break-duty" type="range" min="0" max="100" step="1" value="0">
        <span id="break-duty-label">0% (PWM 0)</span>
      </label>
      <button type="button" id="break-spin">Hold to spin</button>
      <p id="break-link" class="hint">Release to stop. PWM_OFFSET in the sketch is roughly this PWM value for the slower wheel.</p>
    </div>

    <div class="opt" data-modes="*">
      <h3>Lights</h3>
      <label class="check">
        <input id="all-lights" type="checkbox" disabled>
        Force lights on
      </label>
      <p id="all-lights-error" class="bad" role="status" hidden></p>
      <label class="speed">Camera darkness threshold
        <input id="camera-light-threshold" type="number" min="0" max="255" step="1" disabled>
      </label>
      <p id="camera-light-status" class="note" role="status"></p>
      <p id="sensors"></p>
    </div>

    <details class="opt" id="rowcal" data-modes="drive merge_test">
      <summary>Distance calibration (image row to real distance)</summary>
      <p class="note">1. Put an object on the floor at a measured distance from the lens. 2. Drag the pink line on the camera view to the object's bottom edge, where it touches the floor (or use the buttons / arrow keys). 3. Type the real distance and press Record. Repeat at 5 or more distances (for example 25, 30, 40, 50, 75, 100 cm). The short marks on the right edge of the video are where the current calibration puts those distances.</p>
      <div class="rowtools">
        <label>Row <input id="row-input" type="number" min="0" max="239.5" step="0.5"></label>
        <button type="button" id="row-up">&#9650; 1</button><button type="button" id="row-down">&#9660; 1</button>
        <span>current calibration says: <b id="row-model">-</b></span>
      </div>
      <div class="rowtools">
        <label>Real distance (cm) <input id="row-real" type="number" min="1" step="0.5" inputmode="decimal"></label>
        <button type="button" id="row-record">Record</button>
        <button type="button" id="row-clear">Clear all</button>
        <a href="/rowpoints.csv" download="row-distance-points.csv" style="color:#c8c2b2">Download CSV</a>
      </div>
      <table><thead><tr><th>#</th><th>row</th><th>real cm</th><th>model cm</th><th>error</th><th></th></tr></thead><tbody id="row-table"></tbody></table>
      <pre id="row-fit" style="white-space:pre-wrap;font:13px/1.4 ui-monospace,Menlo,monospace;color:#9fd77a;margin:8px 0 0"></pre>
      <p class="note">The points are saved on the car (row-distance-points.json in the app folder), so I can read them. The fit keeps the camera height from config and adjusts the horizon (and the focal length with 3 or more points).</p>
    </details>

    <details class="opt" id="color-calibration" data-modes="drive merge_test">
      <summary>Color calibration</summary>
      <label class="check">
        <input id="hue-enabled" type="checkbox" disabled>
        Hue calibration
      </label>
      <label class="speed">Tape hue offset
        <input id="hue-offset" type="range" min="-90" max="90" step="1" value="0" disabled>
        <span id="hue-value">0°</span>
      </label>
      <label class="check">
        <input id="color-preview-enabled" type="checkbox">
        Strong color preview
      </label>
      <img id="color-preview" class="birdseye" alt="Highlighted tape and orange obstacle pixels" hidden>
      <p id="hue-status" class="note" role="status">Adjust while parked. Orange highlights show pixels used to find obstacles.</p>
    </details>

    <details class="opt" id="obstacle-panel" data-modes="drive merge_test">
      <summary>Obstacle mask (orange segmentation)</summary>
      <img id="obstacle-mask" class="birdseye" alt="Camera view with only the orange pixels lit">
      <p class="hint">Lit pixels are what counts as orange. Boxes are blobs that passed the shape checks. Adjust OBSTACLE_HSV_RANGES in config.py until the obstacle is lit and the red tape is not.</p>
    </details>
  </div>
  <section class="scene" aria-label="Live track views">
    <div class="scene-panes">
      <div class="tracking">
        <img id="tapemap" src="/tapemap.mjpg" alt="Line tracking: the tape around the car, including tape no longer in view">
        <button type="button" id="map-clear">Clear map</button>
      </div>
      <canvas id="scene-perspective" width="500" height="340" role="img"
              aria-label="Perspective view of detected tape, objects, and planned path"></canvas>
    </div>
    <p class="note" id="scene-status">Waiting for camera…</p>
    <p class="note" id="lane-coverage" hidden></p>
    <details>
      <summary>Lidar scan</summary>
      <p class="note" id="lidar-status">Waiting for lidar…</p>
      <canvas id="lidar-scan" width="340" height="340" role="img"
              aria-label="Top-down lidar returns in sensor coordinates"></canvas>
    </details>
  </section>
  </div>

  <div class="info">
    <div class="lanebar">
      <span class="title">Lane</span>
      <div class="lanes3" id="lane-diagram" aria-label="Which lane the camera sees">
        <span class="tape red"></span><span class="cell" data-lane="0">1</span>
        <span class="tape yellow"></span><span class="cell" data-lane="1">2</span>
        <span class="tape yellow"></span><span class="cell" data-lane="2">3</span>
        <span class="tape red"></span>
      </div>
      <span id="lane-text">No lane</span>
    </div>
    <div class="lanebar">
      <span class="title">Obstacle</span>
      <span id="obstacle-text">None seen</span>
    </div>
  </div>


  <h2>Output</h2>
  <pre id="log"></pre>
  <p class="hint">Space bar or Esc = Stop. Closing this page stops a self-driving mode within a few seconds.</p>
</main>
<script>
const scenePerspective = document.getElementById("scene-perspective").getContext("2d");
const sceneStatus = document.getElementById("scene-status");
const laneCoverage = document.getElementById("lane-coverage");
let sceneFrom = null;
let sceneTarget = null;
let sceneStarted = 0;
let sceneAnimation = 0;

function sceneAt(now) {
  if (!sceneFrom || !sceneTarget) return sceneTarget;
  const fraction = Math.min(1, Math.max(0, (now - sceneStarted) / 100));
  function move(point, old) {
    if (!old || Math.hypot(point[0] - old[0], point[1] - old[1]) > 18) return point;
    return point.map((value, i) => old[i] + (value - old[i]) * fraction);
  }
  const plan = sceneTarget.plan;
  const oldPlan = sceneFrom.plan;
  const samePath = plan && oldPlan && plan.merge === oldPlan.merge
    && plan.points.length === oldPlan.points.length;
  return {
    ...sceneTarget,
    lines: sceneTarget.lines.map((line, i) => {
      const old = sceneFrom.lines.length === sceneTarget.lines.length ? sceneFrom.lines[i] : null;
      return old?.color === line.color && old.points.length === line.points.length
        ? {...line, points: line.points.map((point, j) => move(point, old.points[j]))} : line;
    }),
    lanes: (sceneTarget.lanes ?? []).map(lane => {
      const old = sceneFrom.lanes?.find(item => item.index === lane.index && item.observed === lane.observed);
      return {...lane, points: lane.points.map((point, i) => move(point, old?.points[i]))};
    }),
    objects: sceneTarget.objects.map((point, i) =>
      move(point, sceneFrom.objects.length === sceneTarget.objects.length ? sceneFrom.objects[i] : null)),
    plan: samePath ? {
      ...plan,
      edges: (plan.edges ?? []).map((edge, j) => edge.map((p, i) => move(p, oldPlan.edges?.[j]?.[i]))),
      points: plan.points.map((point, i) => move(point, oldPlan.points[i])),
      look: plan.look && move(plan.look, oldPlan.look)
    } : plan
  };
}

function drawScene(ctx, scene, perspective) {
  const {width, height} = ctx.canvas;
  const range = scene?.range ?? 120;
  const [carWidth, carLength] = scene?.car ?? [10, 18];
  const scale = (height - 40) / (range + carLength);
  function project([x, z, up = 0]) {
    if (!perspective) return [width / 2 + x * scale, 20 + (range - z) * scale];
    const depth = 1 + (z + carLength) / 52;
    return [width / 2 + x * 4.8 / depth, 26 + (height - 48 - up * 6) / depth];
  }
  function path(points, color, lineWidth = 2, fill = false) {
    ctx.beginPath();
    points.forEach((point, i) => {
      const [x, y] = project(point);
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    });
    if (fill) {
      ctx.closePath();
      ctx.fillStyle = color;
      ctx.fill();
    } else {
      ctx.strokeStyle = color;
      ctx.lineWidth = lineWidth;
      ctx.stroke();
    }
  }
  function box(x, z, w, length, rise, color, side, front) {
    const x0 = x - w / 2, x1 = x + w / 2, z0 = z - length / 2, z1 = z + length / 2;
    if (perspective) {
      path([[x0, z0], [x1, z0], [x1, z0, rise], [x0, z0, rise]], front, 0, true);
      const edge = x >= 0 ? x0 : x1;
      path([[edge, z0], [edge, z1], [edge, z1, rise], [edge, z0, rise]], side, 0, true);
    }
    path([[x0, z0, rise], [x1, z0, rise], [x1, z1, rise], [x0, z1, rise]], color, 0, true);
  }
  ctx.fillStyle = "#10171e";
  ctx.fillRect(0, 0, width, height);
  ctx.lineCap = "round";
  ctx.lineJoin = "round";
  for (let z = 0; z <= range; z += 15) path([[-52, z], [52, z]], "#20313e", 1);
  for (let x = -50; x <= 50; x += 10) path([[x, -carLength], [x, range]], "#20313e", 1);
  for (const lane of scene?.lanes ?? []) {
    ctx.setLineDash(lane.observed ? [2, 5] : [7, 6]);
    path(lane.points, lane.observed ? "#9ad2b2" : "#526775", 2);
    ctx.setLineDash([]);
  }
  for (const line of scene?.lines ?? []) {
    const color = scene?.tape_css?.[line.color] ?? (line.color === "red" ? "#ff6c69" : "#eaca6e");
    const [near, next] = line.points;
    const depth = next[1] - near[1];
    if (depth > 0.01) {
      const slope = (next[0] - near[0]) / depth;
      ctx.setLineDash([4, 5]);
      path([[near[0] - slope * (near[1] + carLength), -carLength], near], color, 2);
      ctx.setLineDash([]);
    }
    path(line.points, color, 3);
  }
  for (const line of scene?.tape_traces ?? []) path(line, "#ffffff", 3);
  if (scene?.mapped_turn) {
    const {point, heading, angle, remembered} = scene.mapped_turn;
    const [x, z] = point;
    const exit = heading + angle;
    if (remembered) ctx.setLineDash([5, 5]);
    path([[x - 12 * Math.sin(heading), z - 12 * Math.cos(heading)], point,
          [x + 12 * Math.sin(exit), z + 12 * Math.cos(exit)]], "#ffcb76", 3);
    ctx.setLineDash([]);
  }
  if (scene?.tracked_lane) {
    const {points, look, quality} = scene.tracked_lane;
    const color = "#bbef7e";
    if (quality !== "two tapes") ctx.setLineDash([5, 5]);
    path(points, color, 3);
    ctx.setLineDash([]);
    if (look) {
      const [x, y] = project(look);
      ctx.beginPath();
      ctx.arc(x, y, 6, 0, 2 * Math.PI);
      ctx.strokeStyle = color;
      ctx.lineWidth = 2;
      ctx.stroke();
    }
  }
  if (scene?.bend_path) {
    // the lane middle laid down on the map (bend_path.py): solid where it was sighted, dashed where a
    // bend is carried on past the last sighting; bright orange while the car follows it
    const {points, observed, active} = scene.bend_path;
    const color = active ? "#ff8c1a" : "rgba(255, 170, 90, 0.55)";
    path(points.slice(0, observed), color, active ? 4 : 2);
    if (points.length > observed) {
      ctx.setLineDash([6, 4]);
      path(points.slice(Math.max(0, observed - 1)), color, 3);
      ctx.setLineDash([]);
    }
  }
  if (scene?.plan) {
    const {points, look, merge} = scene.plan;
    const color = merge ? "#d39cff" : "#55e0f3";
    for (const edge of scene.plan.edges ?? []) path(edge, color, 1.5);
    if (points.length >= 2) {
      path(points, "#10171e", 6);
      path(points, color, 3);
    }
    if (look) {
      const [x, y] = project(look);
      ctx.beginPath();
      ctx.arc(x, y, 4, 0, 2 * Math.PI);
      ctx.fillStyle = color;
      ctx.fill();
    }
  }
  for (const [x, z] of [...(scene?.objects ?? [])].sort((a, b) => b[1] - a[1])) {
    box(x, z + 3, 6, 6, 6, "#ffae67", "#c76d34", "#9d4927");
    const [px, py] = project([x, z, 7]);
    ctx.font = "11px system-ui";
    ctx.textAlign = "center";
    ctx.fillStyle = "#ffc99a";
    ctx.fillText(Math.round(z) + " cm", px, py - 3);
  }
  ctx.fillStyle = "#61d8ee";
  for (const point of scene?.lidar_map ?? []) {
    if (point[1] < -carLength || point[1] > range) continue;
    const [x, y] = project(point);
    ctx.fillRect(x - 1.5, y - 1.5, 3, 3);
  }
  for (const {corners, visible, lidar_checked} of scene?.remembered_objects ?? []) {
    if (corners.every(([, z]) => z < -carLength || z > range)) continue;
    const footprint = corners.map(([x, z]) => [x, Math.max(-carLength, z)]);
    path(footprint, "rgba(255, 139, 60, 0.25)", 0, true);
    if (!visible) ctx.setLineDash([5, 4]);
    path([...footprint, footprint[0]], lidar_checked ? "#61d8ee" : "#ff9d5c", 2);
    ctx.setLineDash([]);
  }
  box(0, -carLength / 2, carWidth, carLength, 4, "#9be5dd", "#367d83", "#448f95");
  path([[-2.4, -5, 4.1], [0, -1, 4.1], [2.4, -5, 4.1]], "#153d47", 2);
}

function showLidar(scan) {
  const status = document.getElementById("lidar-status");
  const canvas = document.getElementById("lidar-scan");
  const ctx = canvas.getContext("2d");
  const center = canvas.width / 2;
  const scale = (center - 12) / scan.range_cm;
  ctx.fillStyle = "#10171e";
  ctx.fillRect(0, 0, canvas.width, canvas.height);
  for (let cm = 50; cm <= scan.range_cm; cm += 50) {
    ctx.beginPath();
    ctx.arc(center, center, cm * scale, 0, Math.PI * 2);
    ctx.strokeStyle = "#344956";
    ctx.stroke();
  }
  ctx.fillStyle = "#61d8ee";
  for (const [x, z] of scan.points) ctx.fillRect(center + x * scale, center - z * scale, 2, 2);
  ctx.fillStyle = "#cde6eb";
  ctx.fillRect(center - 2, center - 2, 4, 4);
  status.textContent = scan.live
    ? `${scan.points.length} returns · 50 cm per ring · up is sensor zero. ${scan.aligned ? "Aligned to car map." : "Mount alignment pending."}`
    : scan.error || "Waiting for a complete scan…";
}

async function refreshScene() {
  try {
    const response = await fetch("/scene", {cache: "no-store"});
    const scene = await response.json();
    if (scene.lidar) showLidar(scene.lidar);
    if (scene?.t === sceneTarget?.t && scene?.plan?.t === sceneTarget?.plan?.t
        && sceneTarget !== null) return;
    const now = performance.now();
    sceneFrom = sceneAt(now);
    sceneTarget = scene;
    sceneStarted = now;
    const turn = scene?.mapped_turn;
    const bendPath = scene?.bend_path;
    sceneStatus.textContent = bendPath?.active
      ? `Bend ${bendPath.direction > 0 ? "right" : "left"}: following the laid path (orange)`
      : turn
      ? `${turn.remembered ? "Remembered" : "Detected"} ${turn.direction} turn · ${Math.max(0, Math.round(turn.point[1]))} cm ahead (preview)`
      : scene?.tracked_lane ? `Mapped aim preview (${scene.tracked_lane.quality})`
      : scene?.t ? "" : "Waiting for camera…";
    const lanes = scene?.lane_coverage ?? [];
    laneCoverage.hidden = lanes.length === 0;
    laneCoverage.textContent = lanes.map(({index, coverage, obstacle_cm}) => {
      const label = lanes.length === 2 ? (index === 0 ? "Left lane" : "Right lane") : `Lane ${index + 1}`;
      return obstacle_cm === null ? `${label}: ${coverage}` : `${label}: obstacle ${Math.round(obstacle_cm)} cm ahead`;
    }).join(" · ");
    cancelAnimationFrame(sceneAnimation);
    function animate(time) {
      const current = sceneAt(time);
      drawScene(scenePerspective, current, true);
      if (time - sceneStarted < 100) sceneAnimation = requestAnimationFrame(animate);
    }
    sceneAnimation = requestAnimationFrame(animate);
  } catch (error) {
    sceneFrom = sceneTarget = null;
    cancelAnimationFrame(sceneAnimation);
    drawScene(scenePerspective, null, true);
    sceneStatus.textContent = "Live track view disconnected.";
    laneCoverage.hidden = true;
  } finally {
    setTimeout(refreshScene, document.hidden ? 1000 : 125);
  }
}

const held = new Set();
let manual = false;
let breakSpinning = false;
let modes = [];
let selected = null;
let running = null;
let logNext = 0;
const speed = document.getElementById("speed");
const speedLabel = document.getElementById("speed-label");
const correction = document.getElementById("correction");
const correctionLabel = document.getElementById("correction-label");
const speedControl = document.getElementById("speed-control");
const speedControlLabel = document.getElementById("speed-control-label");
const straightHold = document.getElementById("straight-hold");
const straightHoldLabel = document.getElementById("straight-hold-label");
const breakWheel = document.getElementById("break-wheel");
const breakDuty = document.getElementById("break-duty");
const breakDutyLabel = document.getElementById("break-duty-label");
const breakSpin = document.getElementById("break-spin");
const breakLink = document.getElementById("break-link");
const vision = document.getElementById("vision");
const visionLabel = document.getElementById("vision-label");
const visionGain = document.getElementById("vision-gain");
const merge = document.getElementById("merge");
const mergeLabel = document.getElementById("merge-label");
const visionGainLabel = document.getElementById("vision-gain-label");
const allLights = document.getElementById("all-lights");
const allLightsError = document.getElementById("all-lights-error");
const cameraLightThreshold = document.getElementById("camera-light-threshold");
const cameraLightStatus = document.getElementById("camera-light-status");
let savingCameraLightThreshold = false;
let cameraLightError = "";
let savingAllLights = false;
const link = document.getElementById("link");
const novideo = document.getElementById("novideo");
const hueEnabled = document.getElementById("hue-enabled");
const hueOffset = document.getElementById("hue-offset");
const hueValue = document.getElementById("hue-value");
const hueStatus = document.getElementById("hue-status");
const colorCalibration = document.getElementById("color-calibration");
const colorPreviewEnabled = document.getElementById("color-preview-enabled");
const colorPreview = document.getElementById("color-preview");
function showColorPreview() {
  const show = colorCalibration.open && colorPreviewEnabled.checked;
  colorPreview.hidden = !show;
  if (show) colorPreview.src = "/color-preview.mjpg";
  else colorPreview.removeAttribute("src");
}
colorPreviewEnabled.addEventListener("change", showColorPreview);
colorCalibration.addEventListener("toggle", showColorPreview);
let savedHue = null;
const modeSelect = document.getElementById("mode-select");
const help = document.getElementById("help");
const stateEl = document.getElementById("state");
const detailEl = document.getElementById("detail");
const sensorsEl = document.getElementById("sensors");
const logEl = document.getElementById("log");
const runBtn = document.getElementById("run");
const haltBtn = document.getElementById("halt");
const laneLeft = document.getElementById("lane-left");
const laneRight = document.getElementById("lane-right");
const laneCells = Array.from(document.querySelectorAll("#lane-diagram .cell"));
const laneText = document.getElementById("lane-text");
const keys = {ArrowUp:"forward", w:"forward", W:"forward",
              ArrowDown:"back", s:"back", S:"back",
              ArrowLeft:"left", a:"left", A:"left",
              ArrowRight:"right", d:"right", D:"right"};

async function post(path, body) {
  const res = await fetch(path, {
    method: "POST",
    headers: {"Content-Type": "application/json"},
    body: JSON.stringify(body || {})
  });
  return res.json();
}

function labelOf(name) {
  const m = modes.find((x) => x.name === name);
  return m ? m.label : name;
}

function drawModes() {
  if (modeSelect.options.length !== modes.length) {
    modeSelect.innerHTML = "";
    modes.forEach((m) => {
      const o = document.createElement("option");
      o.value = m.name;
      o.textContent = m.label;
      modeSelect.appendChild(o);
    });
  }
  if (modeSelect.value !== selected && document.activeElement !== modeSelect) modeSelect.value = selected;
  showOptions();
  modeSelect.disabled = running !== null;     // stop first, then pick another test
  const m = modes.find((x) => x.name === selected);
  help.textContent = m ? m.help : "";
  help.classList.toggle("warn", !!m && m.help.startsWith("PROP"));
}
modeSelect.addEventListener("change", async () => {
  held.clear(); mark();
  const name = modeSelect.value;
  modeSelect.blur();                          // so Space / Esc still stop the car
  apply(await post("/mode", {mode: name}));
});

function apply(data) {
  if (!data || !data.modes) return;
  modes = data.modes;
  selected = data.selected;
  running = data.running;
  manual = running === "web";
  if (!manual && breakSpinning) {
    // Mode change already stops the motors; only clear the UI latch here.
    breakSpinning = false;
    breakSpin.classList.remove("held");
  }
  drawModes();
  document.getElementById("lanes").classList.toggle("hidden", running !== "drive" && running !== "merge_test");
  showLanes(data);
  showCurrentLane(data.lane);
  showObstacle(data.obstacle);
  showSteer(data.steer);
  runBtn.disabled = running !== null;
  haltBtn.disabled = running === null;
  stateEl.classList.toggle("bad", data.result && data.result.startsWith("error"));
  if (running) {
    stateEl.textContent = "Running: " + labelOf(running);
  } else {
    stateEl.textContent = "Selected: " + labelOf(selected) +
      (data.result ? " (last run " + data.result + ")" : "") + ". Press Run.";
  }
  detailEl.textContent = running ? (data.detail || "") : "";
  const stageEl = document.getElementById("stage");
  const st = data.stage || {};
  stageEl.classList.toggle("turning", Boolean(running && st.turning));
  if (!st.name) {
    stageEl.textContent = "";
  } else {
    const fmt = (v) => (v === null || v === undefined) ? "?" : (v > 0 ? "+" : "") + v.toFixed(1) + " cm";
    let html = (running ? "" : "last: ") + st.name +
      " | camera " + fmt(st.camera_cm) + " (lane " + st.camera_lane + "), pose " + fmt(st.pose_cm);
    const m = st.last_merge;
    if (m) html += "<small>merge " + m.direction + " declared done in lane " + m.lane + " after " +
      (m.time_s == null ? "?" : m.time_s) + " s: camera " + fmt(m.camera_cm) + " (camera says lane " +
      m.camera_lane + "), pose " + fmt(m.pose_cm) + ". The follower centres the rest.</small>";
    stageEl.innerHTML = html;
  }
}

function mark() {
  document.querySelectorAll("button[data-dir]").forEach((button) => {
    button.classList.toggle("held", held.has(button.dataset.dir));
  });
}

// Tank steer: Left/Right alone spins in place (one wheel forward, one reverse).
// Forward+Left/Right pivots around the inner wheel.
function speeds() {
  const s = Number(speed.value);
  const fwd = (held.has("forward") ? 1 : 0) - (held.has("back") ? 1 : 0);
  const turn = (held.has("right") ? 1 : 0) - (held.has("left") ? 1 : 0);
  let left = (fwd + turn) * s;
  let right = (fwd - turn) * s;
  const peak = Math.max(Math.abs(left), Math.abs(right));
  if (peak > s) {
    left *= s / peak;
    right *= s / peak;
  }
  // Straight driving only. Slider left slows the left wheel, so the car pulls left.
  if (turn === 0) {
    const c = Number(correction.value) / 100;
    left *= 1 - Math.max(0, -c);
    right *= 1 - Math.max(0, c);
  }
  return {left: left, right: right};
}

function show(data, ok) {
  link.classList.toggle("bad", !ok || data.blocked);
  if (!ok) {
    link.textContent = "No connection to the microcontroller";
    return;
  }
  const l = data.left.toFixed(1);
  const r = data.right.toFixed(1);
  link.textContent = data.blocked
    ? "Front is blocked. Reverse still works. Wheels " + l + " / " + r + " cm/s"
    : "Wheels " + l + " / " + r + " cm/s";
}

function breakDuties() {
  const duty = Number(breakDuty.value);
  const wheel = breakWheel.value;
  if (wheel === "left") return {left: duty, right: 0};
  if (wheel === "right") return {left: 0, right: duty};
  return {left: duty, right: duty};
}

function showBreak(data, ok) {
  if (!ok || !data) {
    breakLink.textContent = "No connection to the microcontroller";
    breakLink.classList.add("bad");
    return;
  }
  breakLink.classList.remove("bad");
  const pwmL = Math.round(Math.abs(data.left) * 255 / 100);
  const pwmR = Math.round(Math.abs(data.right) * 255 / 100);
  breakLink.textContent = breakSpinning
    ? ("Spinning raw duty L " + data.left + "% (PWM " + pwmL +
       ") / R " + data.right + "% (PWM " + pwmR + "). Release to stop.")
    : "Release to stop. PWM_OFFSET in the sketch is roughly this PWM value for the slower wheel.";
}

async function send() {
  if (!manual) return;
  // Breakaway test owns the motors while Spin is held.
  if (breakSpinning) {
    try {
      const res = await fetch("/duty", {
        method: "POST",
        headers: {"Content-Type": "application/json"},
        body: JSON.stringify(breakDuties())
      });
      showBreak(await res.json(), res.ok);
    } catch (err) {
      showBreak(null, false);
    }
    return;
  }
  try {
    const res = await fetch("/drive", {
      method: "POST",
      headers: {"Content-Type": "application/json"},
      body: JSON.stringify(speeds())
    });
    show(await res.json(), res.ok);
  } catch (err) {
    show(null, false);
  }
}

// The IMU and the wheel commands, under Run and Stop.
const liveBox = document.getElementById("livebox");
const fx = (v, d) => (v === null || v === undefined || Number.isNaN(v)) ? "  --" : (v >= 0 ? "+" : "") + v.toFixed(d);
function showLive(data) {
  const lines = [];
  const imu = data.imu;
  if (!imu || imu.heard === null || imu.heard > 1.0) {
    lines.push('<span class="bad">IMU  no message from the car</span>');
  } else if (!imu.ok) {
    lines.push('<span class="bad">IMU  BNO085 not found (0x4A)</span>');
  } else if (imu.age === null || imu.age > 1.0) {
    lines.push('<span class="bad">IMU  BNO085 stopped reporting</span>');
  } else {
    lines.push("IMU  BNO085 ok");
    lines.push("yaw   " + fx(imu.yaw, 1) + " deg");
    lines.push("pitch " + fx(imu.pitch, 1) + " deg");
    lines.push("roll  " + fx(imu.roll, 1) + " deg");
    lines.push("gyro x " + fx(imu.gx, 2) + " y " + fx(imu.gy, 2));
    lines.push("gyro z " + fx(imu.gz, 2) + " rad/s");
  }
  const t = data.turn;
  if (t && t.wanted !== null && t.wanted !== undefined) {
    lines.push("");
    lines.push("turn want " + fx(t.wanted, 2) + " rad/s");
    lines.push("turn got  " + fx(t.measured, 2) + " (" + t.source + ")");
  }
  const w = data.wheels;
  if (w) {
    lines.push("");
    if (w.kind === "duty") lines.push("duty  L " + w.left.toFixed(0) + "  R " + w.right.toFixed(0) + " %");
    else if (w.kind === "speed") lines.push("speed L " + w.left.toFixed(0) + "  R " + w.right.toFixed(0) + " cm/s");
    else lines.push("wheels stopped");
  }
  const encoder = data.wheel_distance_cm;
  if (encoder) {
    lines.push("");
    lines.push(data.wheel_encoders_enabled
      ? "Encoders (cm)  Left " + fx(encoder.left, 1) + "  Right " + fx(encoder.right, 1)
      : "Encoders disabled");
  }
  liveBox.innerHTML = lines.join("\n");
}

// The tuning rows are built from what the server says it can change.
const tuneBox = document.getElementById("tune");
const tuneInputs = {};
function showTune(items) {
  if (!items) return;
  if (!tuneBox.children.length) {
    let group = null;
    let section = null;
    for (const it of items) {
      if (it.group !== group) {
        group = it.group;
        section = document.createElement("details");
        const title = document.createElement("summary");
        title.textContent = group;
        section.appendChild(title);
        tuneBox.appendChild(section);
      }
      const row = document.createElement("div");
      row.className = "tunerow";
      const name = document.createElement("span");
      name.className = "name";
      name.textContent = it.label;
      const input = document.createElement("input");
      input.type = "number";
      input.min = it.min; input.max = it.max; input.step = it.step;
      input.value = it.value;
      input.addEventListener("change", () => {
        post("/tune", {key: it.key, value: Number(input.value)}).catch(() => {});
      });
      row.append(name, input);
      section.appendChild(row);
      tuneInputs[it.key] = input;
    }
    return;
  }
  for (const it of items) {
    const input = tuneInputs[it.key];
    if (input && document.activeElement !== input && Math.abs(Number(input.value) - it.value) > 1e-9) {
      input.value = it.value;
    }
  }
}
// Only the options that belong to the selected mode are shown, all of them at once.
let shownMode = null;
function showOptions() {
  if (shownMode === selected) return;
  shownMode = selected;
  document.querySelectorAll(".opt").forEach((el) => {
    const list = (el.dataset.modes || "*").split(" ");
    el.classList.toggle("hidden", !list.includes("*") && !list.includes(selected));
  });
  showObstacleMask();
  layoutRowcal();
}

function showSpeed() {
  speedLabel.textContent = Number(speed.value) === 0 ? "0 (observe only)"
                                                      : Number(speed.value).toFixed(0) + " cm/s";
}
// New key: the old "speed" was saved in m/s.
const savedSpeed = Number(localStorage.getItem("speedCm"));
if (localStorage.getItem("speedCm") !== null && savedSpeed >= 0 && savedSpeed <= 75) speed.value = String(savedSpeed);
showSpeed();
function postSpeed() {
  localStorage.setItem("speedCm", speed.value);
  showSpeed();
  post("/speed", {speed: Number(speed.value)}).catch(() => {});
}
let speedDragging = false;
speed.addEventListener("pointerdown", () => { speedDragging = true; });
speed.addEventListener("pointerup", () => { speedDragging = false; });
speed.addEventListener("pointercancel", () => { speedDragging = false; });
speed.addEventListener("input", postSpeed);

// Lane-following duty (percent). The server keeps it for the run; the page re-sends it on load.
const baseDuty = document.getElementById("base-duty");
const baseDutyLabel = document.getElementById("base-duty-label");
function showBaseDuty() {
  baseDutyLabel.textContent = Number(baseDuty.value) === 0 ? "0 (observe only)" : Number(baseDuty.value).toFixed(0) + " %";
}
const savedDuty = Number(localStorage.getItem("baseDuty"));
if (localStorage.getItem("baseDuty") !== null && savedDuty >= 0 && savedDuty <= 100) baseDuty.value = String(savedDuty);
showBaseDuty();
function postBaseDuty() {
  localStorage.setItem("baseDuty", baseDuty.value);
  showBaseDuty();
  post("/base-duty", {duty: Number(baseDuty.value)}).catch(() => {});
}
baseDuty.addEventListener("input", postBaseDuty);
speed.addEventListener("change", () => { speedDragging = false; postSpeed(); });

function showSensors(data) {
  const tof = typeof data.tof_cm === "number" && data.tof_cm >= 0
    ? data.tof_cm.toFixed(0) + " cm" : "no reading";
  const level = typeof data.lux === "number" && data.lux >= 0
    ? Math.round(data.lux) + " lux" : "no reading";
  sensorsEl.textContent = "ToF " + tof + " | " + level + " | lights " + (data.lights_on ? "on" : "off");
}

function showCorrection() {
  const c = Number(correction.value);
  correctionLabel.textContent = c === 0 ? "Off" : (c < 0 ? "Left " : "Right ") + Math.abs(c) + "%";
}
correction.value = localStorage.getItem("correction") || "0";
showCorrection();
correction.addEventListener("input", () => {
  localStorage.setItem("correction", correction.value);
  showCorrection();
});

const obstacleText = document.getElementById("obstacle-text");
const obstacleImg = document.getElementById("obstacle-mask");
const obstaclePanel = document.getElementById("obstacle-panel");
function showObstacleMask() {
  if (obstaclePanel.open && selected === "drive") obstacleImg.src = "/obstacles.mjpg";
  else obstacleImg.removeAttribute("src");
}
obstaclePanel.open = localStorage.getItem("obstacleMask") === "1";
obstaclePanel.addEventListener("toggle", () => {
  localStorage.setItem("obstacleMask", obstaclePanel.open ? "1" : "0");
  showObstacleMask();
});
const steerL = document.getElementById("steer-l"), steerR = document.getElementById("steer-r");
const steerFill = document.getElementById("steer-fill"), steerText = document.getElementById("steer-text");
function showSteer(s) {
  steerL.classList.remove("on"); steerR.classList.remove("on");
  steerFill.style.width = "0";
  if (!s) { steerText.textContent = "not driving"; return; }
  const pct = Math.round(s.fraction * 50);              // each side of the centre is 50% of the gauge
  if (s.direction === "left") {
    steerL.classList.add("on"); steerFill.style.background = "#00c8ff";
    steerFill.style.left = (50 - pct) + "%"; steerFill.style.width = pct + "%";
    steerText.textContent = "correcting LEFT";
  } else if (s.direction === "right") {
    steerR.classList.add("on"); steerFill.style.background = "#ffa500";
    steerFill.style.left = "50%"; steerFill.style.width = pct + "%";
    steerText.textContent = "correcting RIGHT";
  } else {
    steerText.textContent = "straight";
  }
}
function showObstacle(o) {
  const blocked = o && typeof o.lane === "number" ? o.lane : null;
  laneCells.forEach((cell) => {
    cell.classList.toggle("blocked", Number(cell.dataset.lane) === blocked);
  });
  if (!o) { obstacleText.textContent = "None seen"; return; }
  let txt = (o.count > 1 ? o.count + " seen, nearest " : "");
  if (o.forward_cm === null) txt += "distance unknown";
  else {
    const side = o.lateral_cm < -2 ? " left" : o.lateral_cm > 2 ? " right" : "";
    txt += o.forward_cm.toFixed(0) + " cm ahead, " + Math.abs(o.lateral_cm).toFixed(0) + " cm" + side;
  }
  const names = ["left lane (1)", "middle lane (2)", "right lane (3)"];
  if (blocked !== null) txt += " · in the " + names[blocked];
  else if (o.forward_cm !== null) txt += " · lane unknown";
  obstacleText.textContent = txt;
}
function showBreakDuty() {
  const duty = Number(breakDuty.value);
  const pwm = Math.round(duty * 255 / 100);
  breakDutyLabel.textContent = duty + "% (PWM " + pwm + ")";
}
breakDuty.value = localStorage.getItem("breakDuty") || "0";
showBreakDuty();
breakDuty.addEventListener("input", () => {
  localStorage.setItem("breakDuty", breakDuty.value);
  showBreakDuty();
  if (breakSpinning) send();
});
breakWheel.value = localStorage.getItem("breakWheel") || "left";
breakWheel.addEventListener("change", () => {
  localStorage.setItem("breakWheel", breakWheel.value);
  if (breakSpinning) send();
});
function setBreakSpinning(on) {
  breakSpinning = on;
  breakSpin.classList.toggle("held", on);
  if (on) {
    held.clear();
    mark();
  }
  send();
}
breakSpin.addEventListener("pointerdown", (event) => {
  event.preventDefault();
  if (!manual) return;
  breakSpin.setPointerCapture(event.pointerId);
  setBreakSpinning(true);
});
function endBreakSpin() {
  if (!breakSpinning) return;
  setBreakSpinning(false);
}
breakSpin.addEventListener("pointerup", endBreakSpin);
breakSpin.addEventListener("pointercancel", endBreakSpin);
breakSpin.addEventListener("lostpointercapture", endBreakSpin);

function showSpeedControl() {
  speedControlLabel.textContent = speedControl.checked ? "On" : "Off";
}
// New keys (V2): the car now sets wheel PWM from the measured speed line, so these start off.
const savedSpeedControl = localStorage.getItem("speedControlV2");
speedControl.checked = savedSpeedControl === "1";
showSpeedControl();
speedControl.addEventListener("change", () => {
  localStorage.setItem("speedControlV2", speedControl.checked ? "1" : "0");
  showSpeedControl();
  post("/speed-control", {enabled: speedControl.checked}).catch(() => {});
});

function showStraightHold() {
  straightHoldLabel.textContent = straightHold.checked ? "On" : "Off";
}
const savedHold = localStorage.getItem("straightHoldV2");
straightHold.checked = savedHold === "1";
showStraightHold();
straightHold.addEventListener("change", () => {
  localStorage.setItem("straightHoldV2", straightHold.checked ? "1" : "0");
  showStraightHold();
  post("/straight-hold", {enabled: straightHold.checked}).catch(() => {});
});

function showVision() {
  visionLabel.textContent = vision.checked ? "On" : "Off";
  visionGain.disabled = !vision.checked;
  visionGainLabel.textContent = Number(visionGain.value).toFixed(1) + "×";
}
let visionSynced = false;  // first /status wins so an old localStorage gain cannot overwrite the car
const savedVision = localStorage.getItem("vision");
vision.checked = savedVision === null ? true : savedVision === "1";
const savedGain = localStorage.getItem("visionGain");
if (savedGain !== null && savedGain !== "") {
  const g = Number(savedGain);
  // Old sessions saved gains up to 3×; those weave. Cap what we restore.
  visionGain.value = String(Math.max(0, Math.min(1.5, g > 1.5 ? 0.5 : g)));
}
showVision();
function postVision() {
  localStorage.setItem("vision", vision.checked ? "1" : "0");
  localStorage.setItem("visionGain", visionGain.value);
  showVision();
  post("/vision", {enabled: vision.checked, gain: Number(visionGain.value)}).catch(() => {});
}
vision.addEventListener("change", postVision);
const overlayBox = document.getElementById("show-lanes");
overlayBox.addEventListener("change", () => {
  post("/overlay", {enabled: overlayBox.checked}).catch(() => {});
});
const mergeBack = document.getElementById("merge-back");
document.querySelectorAll('input[name="merge-dir"]').forEach((el) => el.addEventListener("change", () => {
  if (el.checked) post("/merge-test", {direction: el.value}).catch(() => {});
}));
mergeBack.addEventListener("change", () => post("/merge-test", {out_and_back: mergeBack.checked}).catch(() => {}));
const mergeStop = document.getElementById("merge-stop");
mergeStop.addEventListener("change", () => post("/merge-test", {stop_at_done: mergeStop.checked}).catch(() => {}));
const omDuty = document.getElementById("om-duty");
const omDutyLabel = document.getElementById("om-duty-label");
document.querySelectorAll('input[name="om-wheel"]').forEach((el) => el.addEventListener("change", () => {
  if (el.checked) post("/one-motor", {wheel: el.value}).catch(() => {});
}));
document.querySelectorAll('input[name="om-dir"]').forEach((el) => el.addEventListener("change", () => {
  if (el.checked) post("/one-motor", {direction: el.value}).catch(() => {});
}));
omDuty.addEventListener("input", () => {
  omDutyLabel.textContent = omDuty.value + " %";
  post("/one-motor", {duty: Number(omDuty.value)}).catch(() => {});
});
visionGain.addEventListener("input", postVision);

function showMerge() {
  mergeLabel.textContent = Number(merge.value).toFixed(1) + "×";
}
showMerge();
let mergeDragging = false;
function postMerge() {
  showMerge();
  post("/merge", {sharpness: Number(merge.value)}).catch(() => {});
}
merge.addEventListener("pointerdown", () => { mergeDragging = true; });
merge.addEventListener("pointerup", () => { mergeDragging = false; });
merge.addEventListener("pointercancel", () => { mergeDragging = false; });
merge.addEventListener("input", postMerge);
merge.addEventListener("change", () => { mergeDragging = false; postMerge(); });

function showHue(settings) {
  savedHue = settings;
  hueEnabled.checked = settings.enabled;
  hueOffset.value = settings.offset;
  hueEnabled.disabled = false;
  hueOffset.disabled = !settings.enabled;
  hueValue.textContent = (2 * Number(hueOffset.value)) + "°";
}

async function saveHue() {
  hueEnabled.disabled = true;
  hueOffset.disabled = true;
  try {
    const settings = await post("/hue-calibration", {
      enabled: hueEnabled.checked, offset: Number(hueOffset.value)
    });
    if (settings.error) throw new Error(settings.error);
    showHue(settings);
    hueStatus.textContent = "Saved on the car.";
  } catch (error) {
    showHue(savedHue);
    hueStatus.textContent = "Could not save hue calibration. " + error.message;
  }
}
hueEnabled.addEventListener("change", saveHue);
hueOffset.addEventListener("input", () => {
  hueValue.textContent = (2 * Number(hueOffset.value)) + "°";
});
hueOffset.addEventListener("change", saveHue);

function showCurrentLane(lane) {
  // lane: {index, confirmed, left, right} from the camera, or null.
  laneCells.forEach((cell) => {
    const here = !!lane && Number(cell.dataset.lane) === lane.index;
    cell.classList.toggle("here", here);
    cell.classList.toggle("unsure", here && !lane.confirmed);
  });
  if (!lane) {
    laneText.textContent = "No lane";
    return;
  }
  const names = ["Left", "Middle", "Right"];
  const seen = (lane.left || "-") + " | " + (lane.right || "-");
  let where = "";
  if (typeof lane.pos === "number") {
    // Position inside the lane: 0% at its left line, 100% at its right line.
    const frac = Math.min(1, Math.max(0, lane.pos - lane.index));
    where = " · " + Math.round(frac * 100) + "% across";
  }
  laneText.textContent = (names[lane.index] || ("Lane " + (lane.index + 1))) +
    (lane.confirmed ? "" : " (unsure)") + where + " · " + seen;
}
function showLanes(data) {
  const driving = running === "drive" || running === "merge_test";
  const left = driving && !!data.lane_left;
  const right = driving && !!data.lane_right;
  laneLeft.classList.toggle("hidden", !driving);
  laneRight.classList.toggle("hidden", !driving);
  laneLeft.disabled = !left;
  laneRight.disabled = !right;
  // While a change is under way both are unavailable; show which way it is going.
  const changing = driving && data.detail && data.detail.indexOf("CHANGE_LANE") >= 0;
  laneLeft.classList.toggle("busy", !!changing && data.detail.indexOf(" left ") >= 0);
  laneRight.classList.toggle("busy", !!changing && data.detail.indexOf(" right ") >= 0);
}
function changeLane(direction) {
  const button = direction === "left" ? laneLeft : laneRight;
  if (button.disabled) return;
  post("/lane-change", {direction: direction}).catch(() => {});
}
laneLeft.addEventListener("click", () => changeLane("left"));
laneRight.addEventListener("click", () => changeLane("right"));

cameraLightThreshold.addEventListener("change", async () => {
  const threshold = cameraLightThreshold.valueAsNumber;
  if (!cameraLightThreshold.validity.valid || !Number.isInteger(threshold)) return;
  savingCameraLightThreshold = true;
  cameraLightError = "";
  try {
    const data = await post("/camera-light-threshold", {threshold});
    if (data.camera_light_threshold !== threshold) throw new Error("Threshold save failed");
  } catch (err) {
    cameraLightError = "Could not save the threshold. ";
  } finally {
    savingCameraLightThreshold = false;
  }
});

allLights.addEventListener("change", async () => {
  const enabled = allLights.checked;
  savingAllLights = true;
  allLights.disabled = true;
  allLightsError.hidden = true;
  try {
    const data = await post("/all-lights", {enabled});
    if (data.all_lights !== enabled) throw new Error("Light override failed");
  } catch (err) {
    allLights.checked = !enabled;
    allLightsError.textContent = "Could not update the lights.";
    allLightsError.hidden = false;
  } finally {
    savingAllLights = false;
    allLights.disabled = false;
  }
});

document.querySelectorAll("button[data-dir]").forEach((button) => {
  button.addEventListener("pointerdown", (event) => {
    event.preventDefault();
    try { button.setPointerCapture(event.pointerId); } catch (err) {}
    held.add(button.dataset.dir);
    mark();
    send();
  });
  const release = () => {
    held.delete(button.dataset.dir);
    mark();
    send();
  };
  button.addEventListener("pointerup", release);
  button.addEventListener("pointercancel", release);
});

document.getElementById("stop").addEventListener("pointerdown", (event) => {
  event.preventDefault();
  held.clear();
  mark();
  if (breakSpinning) setBreakSpinning(false);
  else send();
});

runBtn.addEventListener("click", async () => apply(await post("/run")));
async function haltAll() {
  held.clear(); mark();
  if (breakSpinning) setBreakSpinning(false);
  else send();
  apply(await post("/stop"));
}
haltBtn.addEventListener("click", haltAll);
document.getElementById("map-clear").addEventListener("click", () => fetch("/tapemap-clear", {method: "POST"}));

window.addEventListener("keydown", (event) => {
  if (event.target === speed || event.target === correction || event.target === straightHold ||
      event.target === speedControl ||
      event.target === vision || event.target === visionGain ||
      event.target === hueEnabled || event.target === hueOffset ||
      event.target === modeSelect ||
      event.target === breakWheel || event.target === breakDuty || event.target === breakSpin) return;
  if (breakSpinning) return;
  if (event.key === " " || event.key === "Escape") {
    event.preventDefault();
    if (manual) {
      held.clear(); mark();
      if (breakSpinning) setBreakSpinning(false);
      else send();
    } else if (running) {
      haltAll();
    }
    return;
  }
  const dir = keys[event.key];
  if (!dir || event.repeat || !manual || event.target === cameraLightThreshold) return;
  event.preventDefault();
  held.add(dir);
  mark();
  send();
});
window.addEventListener("keyup", (event) => {
  const dir = keys[event.key];
  if (!dir) return;
  held.delete(dir);
  mark();
  send();
});
window.addEventListener("blur", () => {
  held.clear();
  mark();
  if (breakSpinning) setBreakSpinning(false);
  else send();
});

setInterval(send, 200);

async function refresh() {
  try {
    const res = await fetch("/status?log=" + logNext);
    const data = await res.json();
    novideo.classList.toggle("hidden", data.camera);
    apply(data);
    showSensors(data);
    if (savedHue === null && data.hue_calibration) showHue(data.hue_calibration);
    if (!savingAllLights && typeof data.all_lights === "boolean") {
      allLights.checked = data.all_lights;
      allLights.disabled = false;
    }
    if (typeof data.camera_light_threshold === "number") {
      cameraLightThreshold.disabled = false;
      if (!savingCameraLightThreshold && document.activeElement !== cameraLightThreshold) {
        cameraLightThreshold.value = data.camera_light_threshold;
      }
      const reading = data.camera_brightness === null ? "Camera unavailable. Using the light sensor."
        : "Camera brightness " + Math.round(data.camera_brightness) + " / 255.";
      cameraLightStatus.textContent = cameraLightError + reading + " Set 0 to disable camera triggering.";
    }
    if (typeof data.speed_control === "boolean" && data.speed_control !== speedControl.checked) {
      post("/speed-control", {enabled: speedControl.checked}).catch(() => {});
    }
    if (typeof data.straight_hold === "boolean" && data.straight_hold !== straightHold.checked) {
      post("/straight-hold", {enabled: straightHold.checked}).catch(() => {});
    }
    // Adopt the car's vision settings once. Do NOT push the page's saved gain
    // onto the car every refresh — that was restoring 2–3× and causing weave.
    if (typeof data.show_lanes === "boolean" && document.activeElement !== overlayBox) overlayBox.checked = data.show_lanes;
    if (!visionSynced && typeof data.vision === "boolean" && typeof data.vision_gain === "number") {
      vision.checked = data.vision;
      visionGain.value = String(Math.max(0, Math.min(1.5, data.vision_gain)));
      localStorage.setItem("vision", vision.checked ? "1" : "0");
      localStorage.setItem("visionGain", visionGain.value);
      showVision();
      visionSynced = true;
    }
    if (data.merge_test) {
      const dir = document.querySelector('input[name="merge-dir"][value="' + data.merge_test.direction + '"]');
      if (dir && !dir.checked) dir.checked = true;
      if (mergeBack.checked !== !!data.merge_test.out_and_back) mergeBack.checked = !!data.merge_test.out_and_back;
      if (mergeStop.checked !== !!data.merge_test.stop_at_done) mergeStop.checked = !!data.merge_test.stop_at_done;
    }
    if (data.one_motor) {
      const w = document.querySelector('input[name="om-wheel"][value="' + data.one_motor.wheel + '"]');
      if (w && !w.checked) w.checked = true;
      const d = document.querySelector('input[name="om-dir"][value="' + data.one_motor.direction + '"]');
      if (d && !d.checked) d.checked = true;
      if (document.activeElement !== omDuty && Number(omDuty.value) !== data.one_motor.duty) {
        omDuty.value = data.one_motor.duty;
        omDutyLabel.textContent = Math.round(data.one_motor.duty) + " %";
      }
    }
    // The server owns the merge sharpness, like the speed.
    if (typeof data.merge_sharpness === "number" && !mergeDragging &&
        Math.abs(data.merge_sharpness - Number(merge.value)) > 0.001) {
      merge.value = String(data.merge_sharpness);
      showMerge();
    }
    // The server owns the speed: another page (or device) may have moved it.
    if (typeof data.speed === "number" && !speedDragging &&
        Math.abs(data.speed - Number(speed.value)) > 0.01) {
      speed.value = String(data.speed);
      localStorage.setItem("speedCm", speed.value);
      showSpeed();
    }
    showLive(data);
    showTune(data.tune);
    if (typeof data.base_duty === "number" && document.activeElement !== baseDuty &&
        Math.abs(data.base_duty - Number(baseDuty.value)) > 0.01) {
      baseDuty.value = String(data.base_duty);
      localStorage.setItem("baseDuty", baseDuty.value);
      showBaseDuty();
    }
    if (data.log.length) {
      const atBottom = logEl.scrollTop + logEl.clientHeight >= logEl.scrollHeight - 4;
      logEl.textContent += data.log.join("\n") + "\n";
      if (logEl.textContent.length > 60000) {
        logEl.textContent = logEl.textContent.slice(-40000);
      }
      if (atBottom) logEl.scrollTop = logEl.scrollHeight;
    }
    logNext = data.log_next;
  } catch (err) {
    stateEl.textContent = "No connection to the microcontroller";
    stateEl.classList.add("bad");
    novideo.classList.remove("hidden");
  }
}

// ---------------------------------------------------------------- distance calibration
const rowcal = document.getElementById("rowcal");
const rowline = document.getElementById("rowline");
const rowticks = document.getElementById("rowticks");
const rowlabel = document.getElementById("rowlabel");
const rowInput = document.getElementById("row-input");
const videoImg = document.getElementById("video");
let calInfo = {frame_w: 320, frame_h: 240, pose: [321.3, 110.6, 10.16]};
let rowVal = Number(localStorage.getItem("rowcal_row") || 160);
let rowPoints = [];
function modelDist(row, hz, f) {
  const H = calInfo.frame_h, ch = calInfo.pose[2];
  f = f === undefined ? calInfo.pose[0] : f; hz = hz === undefined ? calInfo.pose[1] : hz;
  const ang = Math.atan2(H / 2 - hz, f) + Math.atan((row - H / 2) / f);
  return ang > 0.002 ? ch / Math.tan(ang) : Infinity;
}
function modelRow(z) {
  const H = calInfo.frame_h, [f, hz, ch] = calInfo.pose;
  const tilt = Math.atan2(H / 2 - hz, f), s = Math.sin(tilt), c = Math.cos(tilt);
  return H / 2 + f * (ch * c - z * s) / (ch * s + z * c);
}
function imgGeom() {
  const r = videoImg.getBoundingClientRect(), w = videoImg.parentElement.getBoundingClientRect();
  return {top: r.top - w.top, height: r.height, rectTop: r.top};
}
function layoutRowcal() {
  const open = rowcal.open && selected === "drive";
  rowline.classList.toggle("hidden", !open);
  rowticks.innerHTML = "";
  if (!open) return;
  const g = imgGeom();
  rowline.style.top = (g.top + rowVal / calInfo.frame_h * g.height) + "px";
  rowlabel.textContent = "row " + rowVal.toFixed(1);
  rowInput.value = rowVal;
  const d = modelDist(rowVal);
  document.getElementById("row-model").textContent = isFinite(d) ? d.toFixed(1) + " cm" : "above the horizon";
  for (const z of [25, 30, 40, 50, 60, 75, 100, 150]) {
    const row = modelRow(z);
    if (row < 0 || row > calInfo.frame_h) continue;
    const t = document.createElement("div");
    t.className = "rowtick"; t.style.top = (g.top + row / calInfo.frame_h * g.height) + "px";
    t.innerHTML = "<span>" + z + "</span>";
    rowticks.appendChild(t);
  }
}
function setRow(v) {
  v = Math.max(0, Math.min(calInfo.frame_h - 0.5, Math.round(Number(v) * 2) / 2));
  if (!isFinite(v)) return;
  rowVal = v; localStorage.setItem("rowcal_row", String(v)); layoutRowcal();
}
rowline.addEventListener("pointerdown", (e) => { rowline.setPointerCapture(e.pointerId); e.preventDefault(); });
rowline.addEventListener("pointermove", (e) => {
  if (!rowline.hasPointerCapture(e.pointerId)) return;
  const g = imgGeom();
  setRow((e.clientY - g.rectTop) / g.height * calInfo.frame_h);
});
rowInput.addEventListener("change", () => setRow(rowInput.value));
document.getElementById("row-up").addEventListener("click", () => setRow(rowVal - 1));
document.getElementById("row-down").addEventListener("click", () => setRow(rowVal + 1));
rowInput.addEventListener("keydown", (e) => {
  if (e.key === "ArrowUp") { e.preventDefault(); setRow(rowVal - 0.5); }
  if (e.key === "ArrowDown") { e.preventDefault(); setRow(rowVal + 0.5); }
});
rowcal.addEventListener("toggle", layoutRowcal);
window.addEventListener("resize", layoutRowcal);
videoImg.addEventListener("load", layoutRowcal);

async function savePoints() {
  try { const r = await post("/rowpoints", {points: rowPoints}); rowPoints = r.points || rowPoints; } catch (e) {}
  renderPoints();
}
document.getElementById("row-record").addEventListener("click", async () => {
  const cm = Number(document.getElementById("row-real").value);
  if (!(cm > 0)) { alert("Type the real distance in cm first."); return; }
  rowPoints.push({row: rowVal, cm: cm, t: Date.now()});
  document.getElementById("row-real").value = "";
  await savePoints();
});
document.getElementById("row-clear").addEventListener("click", async () => {
  if (confirm("Delete all recorded points?")) { rowPoints = []; await savePoints(); }
});
document.getElementById("row-table").addEventListener("click", async (e) => {
  if (e.target.dataset.del !== undefined) { rowPoints.splice(Number(e.target.dataset.del), 1); await savePoints(); }
});
function fitRows(pts, freeFocal) {
  const err = (h, f) => { let s = 0; for (const p of pts) { const d = modelDist(p.row, h, f); if (!isFinite(d)) return Infinity; s += ((d - p.cm) / p.cm) ** 2; } return Math.sqrt(s / pts.length); };
  let best = {e: Infinity, h: calInfo.pose[1], f: calInfo.pose[0]};
  const fs = freeFocal ? Array.from({length: 86}, (_, i) => 180 + i * 4) : [calInfo.pose[0]];
  for (const f of fs) for (let h = 40; h <= 160; h += 0.25) { const e = err(h, f); if (e < best.e) best = {e: e, h: h, f: f}; }
  return best;
}
function renderPoints() {
  const rows = rowPoints.map((p, i) => {
    const m = modelDist(p.row);
    const e = isFinite(m) ? ((m - p.cm) / p.cm * 100) : NaN;
    return "<tr><td>" + (i + 1) + "</td><td>" + p.row.toFixed(1) + "</td><td>" + p.cm + "</td><td>" +
      (isFinite(m) ? m.toFixed(1) : "-") + "</td><td>" + (isFinite(e) ? (e >= 0 ? "+" : "") + e.toFixed(0) + "%" : "-") +
      "</td><td><button data-del='" + i + "'>x</button></td></tr>";
  });
  document.getElementById("row-table").innerHTML = rows.join("");
  const out = [];
  if (rowPoints.length >= 1) {
    const cur = fitRows(rowPoints.map((p) => p), false); // horizon only
    const f = fitRows(rowPoints, false);
    let curErr = 0; for (const p of rowPoints) curErr += ((modelDist(p.row) - p.cm) / p.cm) ** 2;
    out.push("current calibration, rms error: " + (Math.sqrt(curErr / rowPoints.length) * 100).toFixed(0) + "%");
    out.push("fit, horizon only (focal " + calInfo.pose[0] + ", height " + calInfo.pose[2] + " kept): horizon " + f.h.toFixed(2) + ", rms error " + (f.e * 100).toFixed(1) + "%");
    if (rowPoints.length >= 3) {
      const g = fitRows(rowPoints, true);
      out.push("fit, horizon + focal: horizon " + g.h.toFixed(2) + ", focal " + g.f.toFixed(0) + " px, rms error " + (g.e * 100).toFixed(1) + "%");
      out.push("  -> OBSTACLE_POSE = (" + g.f.toFixed(1) + ", " + g.h.toFixed(1) + ", " + calInfo.pose[2] + ")");
    }
  }
  document.getElementById("row-fit").textContent = out.join("\n");
}
(async () => {
  try { calInfo = await (await fetch("/calibration")).json(); } catch (e) {}
  try { rowPoints = (await (await fetch("/rowpoints")).json()).points || []; } catch (e) {}
  renderPoints(); layoutRowcal();
})();
setInterval(refresh, 400);
refreshScene();
refresh();
</script>
</body>
</html>
"""


def _clamp_speed(value):
    try:
        speed = float(value)
    except (TypeError, ValueError):
        return None
    if speed != speed or speed in (float("inf"), float("-inf")):
        return None
    limit = config.WEB_MAX_SPEED
    return max(-limit, min(limit, speed))


def _clamp_duty(value):
    """Duty cycle percent for set_duty, -100..100."""
    try:
        duty = float(value)
    except (TypeError, ValueError):
        return None
    if duty != duty or duty in (float("inf"), float("-inf")):
        return None
    return max(-100.0, min(100.0, duty))


def _front_cm():
    """Nearest front lidar distance in cm, or None if there is no reading."""
    from lidar import lidar
    front = lidar.read().front
    if isinstance(front, float) and (front != front or front == float("inf") or front == float("-inf")):
        return None
    return front


def _tof_cm():
    """VL53L1X distance in cm, or None if the sensor has no reading."""
    try:
        distance = float(hardware.sensors.get("tof_cm"))
    except (TypeError, ValueError):
        return None
    if distance < 0 or distance != distance or distance in (float("inf"), float("-inf")):
        return None
    return distance


def _front_blocked():
    front = _front_cm()
    tof = _tof_cm()
    lidar_blocked = front is not None and front < config.ESTOP_DISTANCE_CM
    tof_blocked = tof is not None and tof < config.ESTOP_DISTANCE_CM
    return lidar_blocked or tof_blocked


def _apply(left, right):
    """Command both wheels. Positive speed is forward. A close obstacle
    drops any forward component so the car can still back away."""
    blocked = _front_blocked()
    if blocked:
        left = min(left, 0.0)
        right = min(right, 0.0)
    _command["left"] = left
    _command["right"] = right
    _command["blocked"] = blocked
    if left == 0.0 and right == 0.0:
        car_link.stop()
    else:
        car_link.set_wheel_speeds(left, right)
    return {"left": left, "right": right, "blocked": blocked}


class _Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        path = self.path.split("?", 1)[0]
        if path in ("/drive", "/duty", "/status", "/stream.mjpg", "/birdseye.mjpg", "/tapemap.mjpg", "/tapemap-clear", "/obstacles.mjpg", "/color-preview.mjpg", "/raw.jpg", "/mode", "/run",
                    "/stop", "/straight-hold", "/speed-control", "/vision", "/overlay", "/speed", "/base-duty", "/tune", "/merge", "/merge-test", "/one-motor",
                    "/all-lights", "/lane-change", "/scene"):
            return
        super().log_message(fmt, *args)

    def _send(self, code, body, content_type, extra=None):
        data = body if isinstance(body, bytes) else body.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        if extra:
            for key, value in extra:
                self.send_header(key, value)
        self.end_headers()
        self.wfile.write(data)

    def _json(self, code, obj):
        self._send(code, json.dumps(obj), "application/json")

    def do_GET(self):
        url = urlparse(self.path)
        try:
            if url.path == "/":
                self._send(200, _PAGE, "text/html; charset=utf-8")
            elif url.path == "/status":
                modes.heartbeat()
                try:
                    since = int(parse_qs(url.query).get("log", ["0"])[0])
                except ValueError:
                    since = 0
                self._json(200, self._status(since))
            elif url.path == "/scene":
                scene = vision.latest_scene()
                if scene is not None:
                    plan = lanepath.current()
                    path = None
                    if plan is not None and plan["state"] in ("FOLLOW_LANE", "SLOW", "CHANGE_LANE"):
                        path = {"t": plan["t"], "points": plan["pts"], "look": plan["look"],
                                "merge": plan["state"] == "CHANGE_LANE", "edges": plan.get("edges", [])}
                    scene = {**scene, "plan": path}
                scene = scene or {"t": None, "lines": [], "objects": []}
                from lidar import lidar
                _, scan = lidar.scan()
                scene["lidar"] = {**lidar.stats, "range_cm": config.LIDAR_MAX_RANGE_CM,
                                  "points": lidar.points(scan)}
                self._json(200, scene)
            elif url.path == "/stream.mjpg":
                self._stream(vision.latest_stream)
            elif url.path == "/calibration":
                self._json(200, {"frame_w": config.FRAME_WIDTH, "frame_h": config.FRAME_HEIGHT,
                                 "pose": list(config.OBSTACLE_POSE) if config.OBSTACLE_POSE else [321.3, 110.6, 10.16]})
            elif url.path == "/rowpoints":
                self._json(200, {"points": rowcal.load()})
            elif url.path == "/rowpoints.csv":
                self._send(200, rowcal.csv_text(), "text/csv; charset=utf-8")
            elif url.path == "/birdseye.mjpg":
                self._stream(vision.latest_birdseye)
            elif url.path == "/tapemap.mjpg":
                self._stream(vision.latest_tapemap)
            elif url.path == "/obstacles.mjpg":
                self._stream(vision.latest_obstacle_mask)
            elif url.path == "/color-preview.mjpg":
                self._stream(vision.latest_color_preview)
            elif url.path == "/raw.jpg":
                # The camera frame with no overlay, for color tuning.
                _fid, frame = vision.latest_frame()
                if frame is None:
                    self._json(503, {"error": "No camera frame yet."})
                    return
                import cv2
                ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 95])
                self._send(200, buf.tobytes(), "image/jpeg")
            else:
                self._send(404, "Not found\n", "text/plain; charset=utf-8")
        except (BrokenPipeError, ConnectionResetError):
            pass

    def _body(self):
        length = int(self.headers.get("Content-Length", "0"))
        if length < 0 or length > 200:
            raise ValueError("body too large")
        payload = json.loads(self.rfile.read(length) or b"{}")
        if not isinstance(payload, dict):
            raise ValueError("expected an object")
        return payload

    def do_POST(self):
        path = self.path.split("?", 1)[0]
        try:
            if path == "/drive":
                self._drive()
            elif path == "/duty":
                self._duty()
            elif path == "/mode":
                try:
                    modes.select(self._body().get("mode"))
                except (ValueError, json.JSONDecodeError, UnicodeDecodeError) as exc:
                    self._json(400, {"error": str(exc)})
                    return
                _apply(0.0, 0.0)
                self._json(200, self._status(None))
            elif path == "/run":
                modes.run()
                self._json(200, self._status(None))
            elif path == "/stop":
                modes.stop()
                _apply(0.0, 0.0)
                self._json(200, self._status(None))
            elif path == "/tapemap-clear":
                vision.clear_tapemap()
                self._json(200, {"ok": True})
            elif path == "/straight-hold":
                self._straight_hold()
            elif path == "/speed-control":
                self._speed_control()
            elif path == "/vision":
                self._vision()
            elif path == "/overlay":
                self._overlay()
            elif path == "/merge":
                self._merge()
            elif path == "/merge-test":
                body = self._body()
                self._json(200, {"merge_test": modes.set_merge_test_options(
                    body.get("direction"), body.get("out_and_back"), body.get("stop_at_done"))})
            elif path == "/one-motor":
                body = self._body()
                self._json(200, {"one_motor": modes.set_one_motor_options(
                    body.get("wheel"), body.get("duty"), body.get("direction"))})
            elif path == "/hue-calibration":
                self._hue_calibration()
            elif path == "/speed":
                self._speed()
            elif path == "/base-duty":
                self._base_duty()
            elif path == "/tune":
                self._tune()
            elif path == "/all-lights":
                self._all_lights()
            elif path == "/camera-light-threshold":
                self._camera_light_threshold()
            elif path == "/rowpoints":
                self._json(200, {"points": rowcal.save(self._body().get("points"))})
            elif path == "/lane-change":
                self._lane_change()
            else:
                self._send(404, "Not found\n", "text/plain; charset=utf-8")
        except (BrokenPipeError, ConnectionResetError):
            pass
        except OSError as exc:
            print(f"Could not save dashboard settings: {exc}")
            self._json(500, {"error": "Could not save dashboard settings"})

    def _drive(self):
        if not modes.manual_active():
            # Another mode owns the wheels. Don't touch them.
            self._json(409, {"error": "manual driving is not running",
                             "left": 0.0, "right": 0.0, "blocked": False})
            return
        try:
            payload = self._body()
            left = _clamp_speed(payload.get("left"))
            right = _clamp_speed(payload.get("right"))
        except (ValueError, json.JSONDecodeError, UnicodeDecodeError):
            left = right = None
        if left is None or right is None:
            _apply(0.0, 0.0)
            self._json(400, _command)
            return
        self._json(200, _apply(left, right))

    def _duty(self):
        """Raw PWM duty in percent for the breakaway test. Manual mode only."""
        if not modes.manual_active():
            self._json(409, {"error": "manual driving is not running",
                             "left": 0, "right": 0})
            return
        try:
            payload = self._body()
            left = _clamp_duty(payload.get("left"))
            right = _clamp_duty(payload.get("right"))
        except (ValueError, json.JSONDecodeError, UnicodeDecodeError):
            left = right = None
        if left is None or right is None:
            car_link.stop()
            self._json(400, {"error": "duty must be a number from -100 to 100",
                             "left": 0, "right": 0})
            return
        if left == 0 and right == 0:
            car_link.stop()
        else:
            car_link.set_duty(left, right)
        self._json(200, {"left": left, "right": right})

    def _straight_hold(self):
        try:
            enabled = self._body().get("enabled")
            if not isinstance(enabled, bool):
                raise ValueError("enabled must be true or false")
        except (ValueError, json.JSONDecodeError, UnicodeDecodeError) as exc:
            self._json(400, {"error": str(exc)})
            return
        car_link.set_straight_hold(enabled)
        self._json(200, {"straight_hold": car_link.straight_hold_enabled()})

    def _speed_control(self):
        try:
            enabled = self._body().get("enabled")
            if not isinstance(enabled, bool):
                raise ValueError("enabled must be true or false")
        except (ValueError, json.JSONDecodeError, UnicodeDecodeError) as exc:
            self._json(400, {"error": str(exc)})
            return
        car_link.set_speed_control(enabled)
        self._json(200, {"speed_control": car_link.speed_control_enabled()})

    def _overlay(self):
        """Draw (or stop drawing) the detected lines on the camera video. Detection itself keeps running."""
        try:
            enabled = self._body().get("enabled")
            if not isinstance(enabled, bool):
                raise ValueError("enabled must be true or false")
        except (TypeError, ValueError, json.JSONDecodeError, UnicodeDecodeError) as exc:
            self._json(400, {"error": str(exc)})
            return
        save_tuning(SHOW_LANES=enabled)
        self._json(200, {"show_lanes": bool(config.SHOW_LANES)})

    def _vision(self):
        try:
            payload = self._body()
            enabled = payload.get("enabled")
            gain = float(payload.get("gain"))
            if not isinstance(enabled, bool) or gain != gain or gain in (float("inf"), float("-inf")):
                raise ValueError("enabled must be true or false, and gain a number")
        except (TypeError, ValueError, json.JSONDecodeError, UnicodeDecodeError) as exc:
            self._json(400, {"error": str(exc)})
            return
        save_tuning(VISION_CONTROL=enabled, VISION_GAIN=max(0.0, min(1.5, gain)))
        self._json(200, {"vision": config.VISION_CONTROL, "vision_gain": config.VISION_GAIN})

    def _merge(self):
        try:
            value = float(self._body().get("sharpness"))
            if value != value or value in (float("inf"), float("-inf")):
                raise ValueError("sharpness must be a number")
        except (TypeError, ValueError, json.JSONDecodeError, UnicodeDecodeError) as exc:
            self._json(400, {"error": str(exc)})
            return
        save_tuning(MERGE_SHARPNESS=max(0.5, min(3.0, value)))
        self._json(200, {"merge_sharpness": config.MERGE_SHARPNESS})

    def _speed(self):
        try:
            speed = float(self._body().get("speed"))
            if speed != speed or speed in (float("inf"), float("-inf")):
                raise ValueError("speed must be a number")
        except (TypeError, ValueError, json.JSONDecodeError, UnicodeDecodeError) as exc:
            self._json(400, {"error": str(exc)})
            return
        speed = max(0.0, min(config.WEB_MAX_SPEED, speed))
        save_tuning(CRUISE_SPEED=speed)
        self._json(200, {"speed": config.CRUISE_SPEED})

    def _imu_status(self):
        """The BNO085 as the sketch last reported it: gyro (rad/s), orientation (degrees) and age."""
        import math
        import time
        import hardware
        imu = hardware.imu
        age = None if imu["t"] is None else round(time.monotonic() - imu["t"], 2)
        heard = None if imu["heard"] is None else round(time.monotonic() - imu["heard"], 2)
        qw, qx, qy, qz = imu["qw"], imu["qx"], imu["qy"], imu["qz"]
        yaw = math.degrees(math.atan2(2.0 * (qx * qy + qz * qw), qx * qx - qy * qy - qz * qz + qw * qw))
        pitch = math.degrees(math.asin(max(-1.0, min(1.0, -2.0 * (qx * qz - qy * qw)))))
        roll = math.degrees(math.atan2(2.0 * (qy * qz + qx * qw), -qx * qx - qy * qy + qz * qz + qw * qw))
        return {"ok": imu["ok"], "gx": round(imu["gx"], 3), "gy": round(imu["gy"], 3),
                "gz": round(imu["gz"], 3), "yaw": round(yaw, 1), "pitch": round(pitch, 1),
                "roll": round(roll, 1), "age": age, "heard": heard, "count": imu["count"]}

    def _wheels_status(self):
        kind, left, right = hardware.pending_command()
        return {"kind": kind, "left": round(left, 1), "right": round(right, 1)}

    def _tune(self):
        try:
            body = self._body()
            key = body.get("key")
            value = float(body.get("value"))
            if value != value or value in (float("inf"), float("-inf")):
                raise ValueError("value must be a number")
            spec = {name: (lo, hi) for name, _label, lo, hi, _step in TUNE_SPEC}
            if key not in spec:
                raise ValueError("unknown setting")
        except (TypeError, ValueError, json.JSONDecodeError, UnicodeDecodeError) as exc:
            self._json(400, {"error": str(exc)})
            return
        lo, hi = spec[key]
        save_tuning(**{key: max(lo, min(hi, value))})
        self._json(200, {"key": key, "value": getattr(config, key)})

    def _base_duty(self):
        try:
            duty = float(self._body().get("duty"))
            if duty != duty or duty in (float("inf"), float("-inf")):
                raise ValueError("duty must be a number")
        except (TypeError, ValueError, json.JSONDecodeError, UnicodeDecodeError) as exc:
            self._json(400, {"error": str(exc)})
            return
        save_tuning(BASE_DUTY_PCT=max(0.0, min(100.0, duty)))
        self._json(200, {"base_duty": config.BASE_DUTY_PCT})

    def _camera_light_threshold(self):
        try:
            threshold = self._body().get("threshold")
            if type(threshold) is not int or not 0 <= threshold <= 255:
                raise ValueError("threshold must be an integer from 0 to 255")
        except (ValueError, UnicodeDecodeError) as exc:
            self._json(400, {"error": str(exc)})
            return
        save_tuning(CAMERA_LIGHT_THRESHOLD=threshold)
        self._json(200, {"camera_light_threshold": config.CAMERA_LIGHT_THRESHOLD})

    def _all_lights(self):
        try:
            payload = self._body()
            if not isinstance(payload, dict) or not isinstance(payload.get("enabled"), bool):
                raise ValueError("enabled must be true or false")
        except (ValueError, UnicodeDecodeError) as exc:
            self._json(400, {"error": str(exc)})
            return
        enabled = payload["enabled"]
        hardware.set_all_lights(enabled)
        self._json(200, {"all_lights": enabled})

    def _lane_change(self):
        try:
            direction = self._body().get("direction")
            if direction not in ("left", "right"):
                raise ValueError("direction must be left or right")
        except (TypeError, ValueError, json.JSONDecodeError, UnicodeDecodeError) as exc:
            self._json(400, {"error": str(exc)})
            return
        if not modes.request_lane_change(direction):
            self._json(409, {"error": "that lane is not available"})
            return
        self._json(200, self._status(None))

    def _hue_calibration(self):
        try:
            payload = self._body()
            settings = vision.set_hue_calibration(payload.get("enabled"), payload.get("offset"))
        except (ValueError, UnicodeDecodeError) as exc:
            self._json(400, {"error": str(exc)})
            return
        except OSError as exc:
            print(f"Could not save hue calibration: {exc}")
            self._json(500, {"error": "The settings file could not be written."})
            return
        self._json(200, settings)

    def _status(self, since):
        out = modes.status()
        info = lanepath.steer_info(lanepath.current())
        out["steer"] = None if info is None else {"direction": info[0], "fraction": info[1]}
        out.update({
            "camera": vision.camera_ok(),
            "hue_calibration": vision.hue_calibration(),
            "left": _command["left"],
            "right": _command["right"],
            "blocked": _command["blocked"] or _front_blocked(),
            "estop": bool(hardware.telemetry.get("estop")),
            "wheel_encoders_enabled": config.WHEEL_ENCODERS_ENABLED,
            "wheel_distance_cm": {
                "left": hardware.telemetry["left_dist"],
                "right": hardware.telemetry["right_dist"],
            },
            "front": _front_cm(),
            "tof_cm": hardware.sensors["tof_cm"],
            "lux": hardware.sensors["lux"],
            "lights_on": bool(hardware.sensors["lights_on"]),
            "camera_brightness": vision.camera_brightness(),
            "camera_light_threshold": config.CAMERA_LIGHT_THRESHOLD,
            "all_lights": hardware.all_lights_enabled(),
            "speed_control": car_link.speed_control_enabled(),
            "straight_hold": car_link.straight_hold_enabled(),
            "vision": bool(config.VISION_CONTROL),
            "vision_gain": float(config.VISION_GAIN),
            "show_lanes": bool(config.SHOW_LANES),
            "speed": float(config.CRUISE_SPEED),
            "base_duty": float(config.BASE_DUTY_PCT),
            "tune": [{"group": group, "key": name, "label": label, "min": lo, "max": hi, "step": step,
                      "value": float(getattr(config, name))}
                     for group, items in TUNE_GROUPS for name, label, lo, hi, step in items],
            "imu": self._imu_status(),
            "wheels": self._wheels_status(),
            "turn": dict(modes.turn_info),
            "merge_sharpness": float(config.MERGE_SHARPNESS),
            "merge_test": modes.merge_test_options(),
            "one_motor": modes.one_motor_options(),
        })
        lane_left, lane_right = modes.lane_availability()
        out["lane_left"] = lane_left
        out["lane_right"] = lane_right
        out["lane"] = _current_lane()
        out["obstacle"] = _current_obstacle()
        out["obstacle_debug"] = vision.obstacle_debug()
        if since is not None:
            lines, next_id = modes.log.since(since)
            out["log"] = [line for _, line in lines]
            out["log_next"] = next_id
        return out

    def _stream(self, latest_jpeg):
        self.send_response(200)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.end_headers()
        last = None
        while True:
            jpeg = latest_jpeg()
            if jpeg is not None and jpeg is not last:
                last = jpeg
                self.wfile.write(
                    b"--frame\r\n"
                    b"Content-Type: image/jpeg\r\n"
                    b"Content-Length: " + str(len(jpeg)).encode() + b"\r\n\r\n"
                    + jpeg + b"\r\n"
                )
                self.wfile.flush()
            else:
                time.sleep(0.03)


def _current_obstacle():
    """The nearest orange obstacle the camera sees, for the page. None if none."""
    frame_time, obstacles = vision.latest_obstacles()
    if not obstacles or time.monotonic() - frame_time > 1.0:
        return None
    o = obstacles[0]
    return {
        "count": len(obstacles),
        "forward_cm": None if o.forward_cm is None else round(float(o.forward_cm), 1),
        "lateral_cm": None if o.lateral_cm is None else round(float(o.lateral_cm), 1),
        "box": [int(o.x), int(o.y), int(o.w), int(o.h)],
        "lane": o.lane_index,
        "lane_pos": None if o.lane_pos is None else round(float(o.lane_pos), 2),
    }


def _current_lane():
    """Which lane the camera sees right now, for the page. None if no lane."""
    _frame_id, frame_time, lane, _jpeg = vision.latest()
    if lane is None or time.monotonic() - frame_time > 1.0:
        return None
    from lane_detector import lane_pair
    disp = getattr(config, "TAPE_DISPLAY", {})
    left_col, right_col = (disp.get(c, (c,))[0] for c in lane_pair(lane.lane_index))
    return {
        "index": lane.lane_index,
        "pos": None if lane.lane_pos is None else round(float(lane.lane_pos), 2),
        "confirmed": bool(lane.lane_confirmed),
        "left": left_col if lane.left_lane_exists else None,
        "right": right_col if lane.right_lane_exists else None,
    }


def _urls(port):
    found = [f"http://{config.CAR_IP}:{port}", f"http://car.local:{port}"]
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.connect(("8.8.8.8", 80))
        ip = sock.getsockname()[0]
        sock.close()
        if ip and not ip.startswith("127.") and ip != config.CAR_IP:
            print(f"Note: the Pi is on {ip} now, not CAR_IP {config.CAR_IP}.", flush=True)
            found.append(f"http://{ip}:{port}")
    except OSError:
        pass
    return found


def serve(port=None):
    """Serve the page until Ctrl+C. The wheels are stopped on the way out."""
    port = config.WEB_PORT if port is None else port
    vision.start()
    modes.start_watchdog()
    server = ThreadingHTTPServer(("0.0.0.0", port), _Handler)
    server.daemon_threads = True
    print("Car control page:", flush=True)
    for url in _urls(port):
        print(f"  {url}", flush=True)
    print("Pick a mode, press Run. Ctrl+C here quits.", flush=True)
    try:
        server.serve_forever()
    finally:
        modes.stop()
        _apply(0.0, 0.0)
        server.server_close()
