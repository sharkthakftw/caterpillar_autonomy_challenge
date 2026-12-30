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
    if (
      pc.connectionState === "failed" ||
      pc.connectionState === "disconnected"
    ) {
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
  "up",
  "down",
  "left",
  "right",
  "brake",
  "shoulder_up",
  "shoulder_down",
  "wrist_up",
  "wrist_down",
]);
// One-shot tool commands: each press runs that arm sequence on the rover.
const CAMERA = new Set(["camera_left", "camera_right", "camera_center"]);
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
  KeyQ: "camera_left",
  KeyE: "camera_right",
  KeyC: "camera_center",
  KeyP: "pause", // toggles
};

const keysHeld = new Set();
const pointersHeld = new Map();
let padHeld = new Set();
const ZERO_AXES = { x: 0, z: 0, shoulder: 0, wrist: 0 };
let axes = ZERO_AXES;
let paused = false;
// Send a center target with the initial state on every page load.
let cameraAngle = 90;
let cameraCommand = 90;
let tool = { name: "", seq: 0 }; // seq increments per press; the rover acts on a change

/** Full control state. Every message carries everything, so a lost one never matters. */
function buildState() {
  const held = new Set([...keysHeld, ...pointersHeld.values(), ...padHeld]);
  function axis(positive, negative, analog) {
    const pos = held.has(positive);
    const neg = held.has(negative);
    return pos || neg ? Number(pos) - Number(neg) : analog;
  }
  const brake = held.has("brake");
  return {
    type: "state",
    drive: {
      x: paused || brake ? 0 : axis("up", "down", axes.x),
      z: paused || brake ? 0 : axis("left", "right", axes.z),
    },
    arm: {
      shoulder: paused
        ? 0
        : axis("shoulder_up", "shoulder_down", axes.shoulder),
      wrist: paused ? 0 : axis("wrist_up", "wrist_down", axes.wrist),
    },
    brake,
    paused,
    tool,
    camera: cameraCommand,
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

function sendState(state = buildState()) {
  if (ws && ws.readyState === WebSocket.OPEN) ws.send(JSON.stringify(state));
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

function updateControls() {
  const state = buildState();
  const { drive, arm } = state;
  setActive("up", drive.x > 0);
  setActive("down", drive.x < 0);
  setActive("left", drive.z > 0);
  setActive("right", drive.z < 0);
  setActive("shoulder_up", arm.shoulder > 0);
  setActive("shoulder_down", arm.shoulder < 0);
  setActive("wrist_up", arm.wrist > 0);
  setActive("wrist_down", arm.wrist < 0);
  setActive("brake", state.brake);
  const held = new Set([...keysHeld, ...pointersHeld.values(), ...padHeld]);
  CAMERA.forEach((command) => setActive(command, !paused && held.has(command)));
  sendState(state);
}

function updateCameraControls() {
  document.getElementById("camera-angle").textContent =
    `Target: ${cameraAngle - 90}°`;
}

function action(command) {
  if (CAMERA.has(command)) {
    if (paused) return;
    cameraAngle =
      command === "camera_center"
        ? 90
        : Math.max(
            0,
            Math.min(180, cameraAngle + (command === "camera_left" ? -45 : 45)),
          );
    cameraCommand = cameraAngle;
    updateCameraControls();
    return;
  }
  if (TOOLS.has(command)) {
    tool = { name: command, seq: (tool.seq + 1) & 0xff };
    setActive(command, true);
    setTimeout(() => setActive(command, false), TAP_MS);
  } else if (command === "pause") {
    paused = !paused;
    setActive("pause", paused);
  }
}

function releaseAll() {
  keysHeld.clear();
  pointersHeld.clear();
  resetPad();
  updateControls();
}

function initControls() {
  document.querySelectorAll("button[data-command]").forEach((btn) => {
    const command = btn.dataset.command;
    if (HOLD.has(command) || CAMERA.has(command)) {
      // drive / arm / brake buttons work while the mouse (or finger) is held down
      btn.addEventListener("pointerdown", (e) => {
        btn.setPointerCapture(e.pointerId);
        pointersHeld.set(e.pointerId, command);
        if (CAMERA.has(command)) action(command);
        updateControls();
      });
      const up = (e) => {
        if (pointersHeld.delete(e.pointerId)) updateControls();
      };
      btn.addEventListener("pointerup", up);
      btn.addEventListener("pointercancel", up);
      btn.addEventListener("lostpointercapture", up);
    } else {
      btn.addEventListener("click", () => {
        action(command);
        updateControls();
      });
    }
    // keep keyboard focus off the buttons so Space / arrows never "click" them
    btn.addEventListener("focus", () => btn.blur());
  });

  window.addEventListener("keydown", (e) => {
    const command = KEYMAP[e.code];
    if (!command) return;
    e.preventDefault();
    if (e.repeat) return;
    if (HOLD.has(command) || CAMERA.has(command)) keysHeld.add(command);
    if (!HOLD.has(command)) action(command);
    updateControls();
  });
  window.addEventListener("keyup", (e) => {
    const command = KEYMAP[e.code];
    if (!command) return;
    e.preventDefault();
    if (keysHeld.delete(command)) updateControls();
  });

  // never leave a key "stuck" down if the page loses focus
  window.addEventListener("blur", releaseAll);
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) releaseAll();
  });

  setInterval(sendState, HEARTBEAT_MS);
}

// ------------------------------------------------------------------ gamepad
const PAD_DEADZONE = 0.15;

function stick(value, steering = false) {
  if (!Number.isFinite(value) || Math.abs(value) <= PAD_DEADZONE) return 0;
  const magnitude =
    (Math.min(1, Math.abs(value)) - PAD_DEADZONE) / (1 - PAD_DEADZONE);
  // Blend in a cubic response for finer steering near center.
  const output = steering ? 0.7 * magnitude + 0.3 * magnitude ** 3 : magnitude;
  // Match UDP precision so sub-percent jitter doesn't trigger extra packets.
  return (Math.sign(value) * Math.round(output * 100)) / 100;
}

// standard-mapping button index -> command
const PAD_BUTTONS = {
  0: "brake", // A
  2: "dig", // X
  3: "dump", // Y
  1: "neutral", // B
  4: "camera_left", // LB
  5: "camera_right", // RB
  11: "camera_center", // R3 (right stick click)
  9: "pause", // Start
  12: "up", // d-pad drives too
  13: "down",
  14: "left",
  15: "right",
};

let padIndex = null;
let needsNeutral = false;

function resetPad() {
  padHeld.clear();
  axes = ZERO_AXES;
  needsNeutral = true;
  updateControls();
}

function readPad(pad) {
  const next = new Set();
  for (const [i, command] of Object.entries(PAD_BUTTONS)) {
    if (pad.buttons[i]?.pressed) next.add(command);
  }
  const nextAxes = {
    x: stick(-pad.axes[1]),
    z: stick(-pad.axes[0], true),
    shoulder: stick(-pad.axes[3]),
    wrist: stick(-pad.axes[2]),
  };
  if (needsNeutral) {
    if (!next.size && !Object.values(nextAxes).some(Boolean))
      needsNeutral = false;
    return;
  }
  const pressed = [...next].filter((c) => !padHeld.has(c));
  if (
    !pressed.length &&
    next.size === padHeld.size &&
    Object.keys(nextAxes).every((k) => nextAxes[k] === axes[k])
  )
    return;

  // Publish one consistent snapshot, including simultaneous brake and stick changes.
  axes = nextAxes;
  padHeld = next;
  for (const command of pressed) action(command);
  updateControls();
}

function pollGamepad() {
  requestAnimationFrame(pollGamepad);
  if (padIndex === null || document.hidden || !document.hasFocus()) return;
  const pad = navigator.getGamepads()[padIndex];
  if (pad?.connected) readPad(pad);
  else if (!needsNeutral) resetPad();
}

function initGamepad() {
  window.addEventListener("gamepadconnected", (e) => {
    if (padIndex === null) padIndex = e.gamepad.index;
    console.info("[gamepad] connected:", e.gamepad.id);
  });
  window.addEventListener("gamepaddisconnected", (e) => {
    if (e.gamepad.index !== padIndex) return;
    padIndex = null;
    resetPad();
  });
  requestAnimationFrame(pollGamepad);
}

// ------------------------------------------------------------------ start
showStatus(null);
updateCameraControls();
initControls();
initGamepad();
connectBackend();
initVideo(document.getElementById("video"));
