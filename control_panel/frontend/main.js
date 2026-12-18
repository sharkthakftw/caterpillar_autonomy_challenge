// Laptop backend (backend.py). It forwards the control state to the rover over UDP.
const BACKEND_WS_URL = "ws://localhost:8765";

// MediaMTX WHEP endpoint (must end in /whep — "/rover/" is only the viewer web page)
const STREAM_URL = "http://localhost:8889/rover/whep";

// state is re-sent at least this often; the backend zeroes motion after 500 ms of silence
const HEARTBEAT_MS = 100;
// how long a tool button stays highlighted after a press
const TAP_MS = 150;
const WS_RETRY_MS = 1000;

function showVideoMessage(container, text) {
  const p = document.createElement("p");
  p.className = "placeholder";
  p.textContent = text;
  container.replaceChildren(p);
}

// resolves once the browser has gathered its ICE candidates (so they go in the offer)
function waitForIceGathering(pc, timeoutMs = 2000) {
  if (pc.iceGatheringState === "complete") return Promise.resolve();
  return new Promise((resolve) => {
    const done = () => {
      pc.removeEventListener("icegatheringstatechange", check);
      resolve();
    };
    const check = () => pc.iceGatheringState === "complete" && done();
    pc.addEventListener("icegatheringstatechange", check);
    setTimeout(done, timeoutMs);
  });
}

const RETRY_MS = 2000;

async function initVideo(container) {
  if (!STREAM_URL) return; // placeholder text stays visible

  const pc = new RTCPeerConnection();
  let retrying = false;
  const retry = (why) => {
    if (retrying) return;
    retrying = true;
    console.warn("[video]", why, "- retrying in", RETRY_MS, "ms");
    showVideoMessage(container, "stream offline – retrying…");
    pc.close();
    setTimeout(() => initVideo(container), RETRY_MS);
  };

  pc.addTransceiver("video", { direction: "recvonly" });
  pc.ontrack = (e) => {
    const v = document.createElement("video");
    v.autoplay = v.muted = v.playsInline = true;
    v.srcObject = e.streams[0] ?? new MediaStream([e.track]);
    container.replaceChildren(v);
    v.play().catch(() => {});
  };
  pc.onconnectionstatechange = () => {
    if (pc.connectionState === "failed" || pc.connectionState === "disconnected") {
      retry("connection " + pc.connectionState);
    }
  };

  try {
    await pc.setLocalDescription(await pc.createOffer());
    await waitForIceGathering(pc);

    const res = await fetch(STREAM_URL, {
      method: "POST",
      headers: { "Content-Type": "application/sdp" },
      body: pc.localDescription.sdp,
    });
    if (!res.ok) {
      // 404 = path "rover" not ready (rover not sending yet)
      throw new Error(`WHEP ${res.status}: ${await res.text()}`);
    }
    await pc.setRemoteDescription({ type: "answer", sdp: await res.text() });
  } catch (err) {
    retry(err.message || err);
  }
}

// ------------------------------------------------------------------ controls
// Hold-type commands: active while the key / mouse button is held down.
const HOLD = new Set([
  "up", "down", "left", "right", "brake",
  "shoulder_up", "shoulder_down", "wrist_up", "wrist_down",
]);
// One-shot tool commands: each press runs that arm sequence on the rover.
const TOOLS = new Set(["dig", "dump", "neutral"]);

const KEYMAP = {
  // drive
  KeyW: "up",
  KeyS: "down",
  KeyA: "left",
  KeyD: "right",
  Space: "brake",
  // arm: up/down arrows = shoulder, left/right arrows = wrist
  ArrowUp: "shoulder_up",
  ArrowDown: "shoulder_down",
  ArrowLeft: "wrist_up",
  ArrowRight: "wrist_down",
  // tool panel
  KeyJ: "dig",
  KeyK: "dump",
  KeyL: "neutral",
  KeyP: "pause", // toggles
};

const held = new Set(); // hold-type commands currently down
let paused = false;
let tool = { name: "", seq: 0 }; // seq increments per press; the rover acts on a change

/** Full control state. Every message carries everything, so a lost one never matters. */
function buildState() {
  const h = (c) => (held.has(c) ? 1 : 0);
  return {
    type: "state",
    drive: { x: h("up") - h("down"), z: h("left") - h("right") },
    arm: {
      shoulder: h("shoulder_up") - h("shoulder_down"),
      wrist: h("wrist_up") - h("wrist_down"),
    },
    brake: held.has("brake"),
    paused,
    tool,
  };
}

// ------------------------------------------------------------------ backend link
let ws = null;

function connectBackend() {
  ws = new WebSocket(BACKEND_WS_URL);
  ws.onopen = () => {
    console.info("[backend] connected");
    sendState();
  };
  ws.onmessage = (e) => {
    let msg;
    try {
      msg = JSON.parse(e.data);
    } catch {
      return;
    }
    if (msg.type === "status") showStatus(msg.rover);
  };
  ws.onclose = () => {
    showStatus(null);
    setTimeout(connectBackend, WS_RETRY_MS);
  };
  ws.onerror = () => ws.close();
}

function sendState() {
  if (ws && ws.readyState === WebSocket.OPEN) ws.send(JSON.stringify(buildState()));
}

// ------------------------------------------------------------------ status dot
const statusEl = document.getElementById("status");
const linkEl = document.getElementById("link-info");
const ARM_MODES = ["idle", "jog", "sequence", "stopped"];

function showStatus(rover) {
  let state, text;
  if (!rover) {
    state = "idle";
    text = "backend offline";
  } else if (!rover.link) {
    state = "error";
    text = "rover not responding";
  } else {
    state = "ok";
    const rtt = rover.rtt_ms == null ? "–" : `${Math.round(rover.rtt_ms)} ms`;
    const arm = ARM_MODES[rover.arm_mode] ?? "?";
    text = `rover ${rtt} · arm ${arm}${rover.paused ? " · PAUSED" : ""}`;
  }
  statusEl.dataset.state = state;
  statusEl.title = text;
  linkEl.textContent = text;
}

// ------------------------------------------------------------------ input handling
function setActive(command, on) {
  document
    .querySelectorAll(`[data-command="${command}"]`)
    .forEach((el) => el.classList.toggle("active", on));
}

function press(command) {
  if (HOLD.has(command)) {
    if (held.has(command)) return;
    held.add(command);
    setActive(command, true);
  } else if (TOOLS.has(command)) {
    tool = { name: command, seq: (tool.seq + 1) & 0xff };
    setActive(command, true);
    setTimeout(() => setActive(command, false), TAP_MS);
  } else if (command === "pause") {
    paused = !paused;
    setActive("pause", paused);
  } else {
    return;
  }
  sendState();
}

function release(command) {
  if (!held.delete(command)) return;
  setActive(command, false);
  sendState();
}

function releaseAll() {
  if (held.size === 0) return;
  for (const c of held) setActive(c, false);
  held.clear();
  sendState();
}

function initControls() {
  document.querySelectorAll("button[data-command]").forEach((btn) => {
    const command = btn.dataset.command;
    if (HOLD.has(command)) {
      // drive / arm / brake buttons work while the mouse (or finger) is held down
      btn.addEventListener("pointerdown", (e) => {
        btn.setPointerCapture(e.pointerId);
        press(command);
      });
      const up = () => release(command);
      btn.addEventListener("pointerup", up);
      btn.addEventListener("pointercancel", up);
      btn.addEventListener("lostpointercapture", up);
    } else {
      btn.addEventListener("click", () => press(command));
    }
    // keep keyboard focus off the buttons so Space / arrows never "click" them
    btn.addEventListener("focus", () => btn.blur());
  });

  window.addEventListener("keydown", (e) => {
    const command = KEYMAP[e.code];
    if (!command) return;
    e.preventDefault();
    if (e.repeat) return;
    press(command);
  });
  window.addEventListener("keyup", (e) => {
    const command = KEYMAP[e.code];
    if (!command) return;
    e.preventDefault();
    release(command);
  });

  // never leave a key "stuck" down if the page loses focus
  window.addEventListener("blur", releaseAll);
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) releaseAll();
  });

  setInterval(sendState, HEARTBEAT_MS);
}

// ------------------------------------------------------------------ gamepad
const PAD_DEADZONE = 0.5;

// standard-mapping button index -> command
const PAD_BUTTONS = {
  0: "brake",    // A
  2: "dig",      // X
  3: "dump",     // Y
  1: "neutral",  // B
  9: "pause",    // Start
  12: "up",      // d-pad drives too
  13: "down",
  14: "left",
  15: "right",
};

let padIndex = null;
const padHeld = new Set(); // commands the gamepad is currently pressing

function padReleaseAll() {
  for (const c of padHeld) release(c);
  padHeld.clear();
}

function pollGamepad() {
  const pad = padIndex !== null ? navigator.getGamepads()[padIndex] : null;
  if (pad) {
    const want = new Set();

    for (const [i, command] of Object.entries(PAD_BUTTONS)) {
      if (pad.buttons[i]?.pressed) want.add(command);
    }

    // left stick = drive, right stick = arm (mirrors W/A/S/D and the arrow keys)
    const [lx, ly, rx, ry] = [0, 1, 2, 3].map((i) => pad.axes[i] ?? 0);
    if (ly < -PAD_DEADZONE) want.add("up");
    if (ly > PAD_DEADZONE) want.add("down");
    if (lx < -PAD_DEADZONE) want.add("left");
    if (lx > PAD_DEADZONE) want.add("right");
    if (ry < -PAD_DEADZONE) want.add("shoulder_up");
    if (ry > PAD_DEADZONE) want.add("shoulder_down");
    if (rx < -PAD_DEADZONE) want.add("wrist_up");
    if (rx > PAD_DEADZONE) want.add("wrist_down");

    // edge-detect: tools and pause fire once per press, hold commands stay held
    for (const c of want) {
      if (!padHeld.has(c)) {
        padHeld.add(c);
        press(c);
      }
    }
    for (const c of [...padHeld]) {
      if (!want.has(c)) {
        padHeld.delete(c);
        release(c);
      }
    }
  }
  requestAnimationFrame(pollGamepad);
}

function initGamepad() {
  window.addEventListener("gamepadconnected", (e) => {
    if (padIndex === null) padIndex = e.gamepad.index;
    console.info("[gamepad] connected:", e.gamepad.id);
  });
  window.addEventListener("gamepaddisconnected", (e) => {
    if (e.gamepad.index !== padIndex) return;
    padIndex = null;
    padReleaseAll(); // unplugging mid-drive must stop the rover
  });
  // keep padHeld in sync with the releaseAll() your blur handler already does
  window.addEventListener("blur", () => padHeld.clear());
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) padHeld.clear();
  });
  requestAnimationFrame(pollGamepad);
}

// ------------------------------------------------------------------ start
showStatus(null);
initControls();
initGamepad();
connectBackend();
initVideo(document.getElementById("video"));
