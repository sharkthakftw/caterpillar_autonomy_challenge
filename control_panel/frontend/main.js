// const API_BASE_URL = "http://PI_IP:8000";
const STREAM_URL = "http://localhost:8889/cam/whep";

const COMMAND_ENDPOINT = "/api/command";

// command is re-sent at this interval on button hold
const HEARTBEAT_MS = 100;

const CLICK_PULSE_MS = 150;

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

async function initVideo(container) {
  if (!STREAM_URL) return; // placeholder text stays visible
  const pc = new RTCPeerConnection();
  pc.addTransceiver("video", { direction: "recvonly" });
  pc.ontrack = (e) => {
    const v = document.createElement("video");
    v.autoplay = v.muted = v.playsInline = true;
    v.srcObject = e.streams[0];
    container.replaceChildren(v);
  };
  await pc.setLocalDescription(await pc.createOffer());
  const res = await fetch(STREAM_URL, {
    method: "POST",
    headers: { "Content-Type": "application/sdp" },
    body: pc.localDescription.sdp,
  });
  await pc.setRemoteDescription({ type: "answer", sdp: await res.text() });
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
    held.set(
      command,
      setInterval(() => sendCommand(command, "press"), HEARTBEAT_MS),
    );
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
  // mouse
  document.querySelectorAll("button[data-command]").forEach((btn) => {
    const command = btn.dataset.command;
    btn.addEventListener("click", () => {
      btn.blur();
      if (held.has(command)) return;
      press(command);
      setTimeout(() => release(command), CLICK_PULSE_MS);
    });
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
