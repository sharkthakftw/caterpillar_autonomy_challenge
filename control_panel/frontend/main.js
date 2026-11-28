// empty to log commands to the browser console
export const API_BASE_URL = "";

export const COMMAND_ENDPOINT = "/api/command";

// command is re-sent at this interval on button hold
export const HEARTBEAT_MS = 100;

export const STREAM_URL = "";

/**
 * Send a command to the Pi.
 * @param {string} command  up | down | left | right | brake | dig | dump | neutral
 * @param {"press"|"release"} state
 */
async function sendCommand(command, state) {
  const body = { command, state };

  if (!API_BASE_URL) {
    console.log(body);
    return;
  }

  try {
    const res = await fetch(API_BASE_URL + COMMAND_ENDPOINT, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body),
    });
    if (!res.ok) console.warn("[api] request failed:", res.status, body);
    setStatus(res.ok ? "ok" : "error");
  } catch (err) {
    console.error("[api] network error:", err, body);
    setStatus("error");
  }
}

// connection dot
const statusEl = document.getElementById("status");
const STATUS_TITLES = {
  ok: "Rover API: connected",
  error: "Rover API: unreachable or failing",
};
function setStatus(state) {
  statusEl.dataset.state = state;
  statusEl.title = STATUS_TITLES[state];
}

// video
function initVideo(container) {
  if (!STREAM_URL) return; // placeholder text stays visible

  const img = document.createElement("img");
  img.src = STREAM_URL;
  img.alt = "Rover camera";
  container.replaceChildren(img);
}

// controls
const HOLD = new Set(["up", "down", "left", "right"]);
const KEYMAP = {
  KeyW: "up",
  KeyS: "down",
  KeyA: "left",
  KeyD: "right",
  Space: "brake",
  KeyJ: "dig",
  KeyK: "dump",
  KeyL: "neutral",
};

const held = new Map(); // command -> heartbeat interval id

function setActive(command, on) {
  document
    .querySelectorAll(`[data-command="${command}"]`)
    .forEach((el) => el.classList.toggle("active", on));
}

function press(command) {
  if (HOLD.has(command)) {
    if (held.has(command)) return;
    sendCommand(command, "press");
    held.set(command, setInterval(() => sendCommand(command, "press"), HEARTBEAT_MS));
  } else {
    if (command === "brake") releaseAllDrive();
    sendCommand(command, "press");
  }
  setActive(command, true);
}

function release(command) {
  if (HOLD.has(command) && held.has(command)) {
    clearInterval(held.get(command));
    held.delete(command);
    sendCommand(command, "release");
  }
  setActive(command, false);
}

function releaseAllDrive() {
  for (const command of [...held.keys()]) release(command);
}

function initControls() {
  // mouse / touch / pen
  document.querySelectorAll("button[data-command]").forEach((btn) => {
    const command = btn.dataset.command;
    btn.addEventListener("pointerdown", (e) => {
      e.preventDefault();
      btn.setPointerCapture(e.pointerId); // so release still fires if the pointer drifts off
      press(command);
    });
    btn.addEventListener("pointerup", () => release(command));
    btn.addEventListener("pointercancel", () => release(command));
    btn.addEventListener("contextmenu", (e) => e.preventDefault());
  });

  // keyboard
  window.addEventListener("keydown", (e) => {
    const command = KEYMAP[e.code];
    if (!command || e.repeat) return;
    e.preventDefault();
    press(command);
  });
  window.addEventListener("keyup", (e) => {
    const command = KEYMAP[e.code];
    if (!command) return;
    e.preventDefault();
    release(command);
  });

  // stop sends if page loses focus
  window.addEventListener("blur", releaseAllDrive);
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) releaseAllDrive();
  });
}

// start
initControls();
initVideo(document.getElementById("video"));
