const byId = id => document.getElementById(id);
const canvas = byId("bevy");
const loading = byId("loading");
const buttons = document.querySelectorAll("button[data-action]");
const status = byId("status");
const car = byId("car");
const degrees = 180 / Math.PI;
const steeringLock = 0.4189 * degrees; // car::STEERING_LOCK, radians to degrees
let racing = false;
let paused = false;
let stopped = false;
let ready = false;
let circuitLength = 0;
let previousZ, previousTime, crossingDistance, lapStart, lap, best;
const speeds = [];

function showStatus() {
    status.textContent = stopped ? "Stopped" : paused ? "Paused" : racing ? "Racing" : "Survey";
    status.className = stopped ? "stopped" : paused ? "" : "live";
}

function resetTiming() {
    previousZ = previousTime = crossingDistance = lapStart = 0;
    lap = 1;
    best = Infinity;
    speeds.length = 0;
    byId("trace").removeAttribute("d");
    byId("lap").textContent = racing ? "Lap 01" : "Survey";
    byId("current").textContent = "00:00.000";
    byId("last").textContent = byId("best").textContent = "--:--.---";
}

resetTiming();

window.racingMap = (road, line) => {
    const nextRace = line.length > 0;
    if (nextRace !== racing) {
        racing = nextRace;
        stopped = false;
        resetTiming();
    }
    byId("lineKey").hidden = !racing;
    showStatus();

    // Use the simulation's X,Z plane directly. The grid points up (−Z).
    if (road.length < 4) return;
    let left = Infinity, right = -Infinity, top = Infinity, bottom = -Infinity;
    circuitLength = 0;
    for (let i = 0; i < road.length; i += 2) {
        const x = road[i], z = road[i + 1];
        left = Math.min(left, x);
        right = Math.max(right, x);
        top = Math.min(top, z);
        bottom = Math.max(bottom, z);
        const j = (i + 2) % road.length;
        circuitLength += Math.hypot(road[j] - x, road[j + 1] - z);
    }
    byId("map").setAttribute("viewBox", [left - 6, top - 6, Math.max(85, right - left + 12), Math.max(70, bottom - top + 12)].join(" "));
    byId("road").setAttribute("d", "M" + road.join(" ") + (racing ? "Z" : ""));
    byId("line").setAttribute("d", racing ? "M" + line.join(" ") + "Z" : "");
};

function clock(seconds) {
    const ms = Math.round(Math.abs(seconds) * 1000);
    const minutes = String(Math.floor(ms / 60000)).padStart(2, "0");
    const secs = String(Math.floor(ms / 1000) % 60).padStart(2, "0");
    return (seconds < 0 ? "−" : "") + minutes + ":" + secs + "." + String(ms % 1000).padStart(3, "0");
}

function timeLap(x, z, yaw, seconds, distance) {
    if (seconds < previousTime) resetTiming();
    // Match Copper Twin's forward grid crossing, interpolated in simulation time.
    if (racing && previousZ > 0 && z <= 0 && Math.abs(x) < 1.2 && Math.cos(yaw) > 0.9 &&
        distance - crossingDistance > 0.8 * circuitLength) {
        const crossing = previousTime + (seconds - previousTime) * previousZ / (previousZ - z);
        const last = crossing - lapStart;
        best = Math.min(best, last);
        crossingDistance = distance;
        lapStart = crossing;
        byId("lap").textContent = "Lap " + String(++lap).padStart(2, "0");
        byId("last").textContent = clock(last);
        byId("best").textContent = clock(best);
    }
    previousTime = seconds;
    previousZ = z;
    byId("current").textContent = clock(seconds - lapStart);
}

function speedTrend(seconds, speed) {
    // Sample at most ten times per simulated second, even during fast frames.
    if (speeds.length && seconds - speeds.at(-1).seconds < 0.1) return;
    speeds.push({ seconds, speed });
    while (speeds[0].seconds < seconds - 10) speeds.shift();
    const scale = 38 / Math.max(1, ...speeds.map(point => point.speed));
    byId("trace").setAttribute("d", "M" + speeds.map(point =>
        [100 + 10 * (point.seconds - seconds), 39 - point.speed * scale].join(" ")
    ).join(" "));
}

window.racingTick = (x, z, yaw, speed, steering, pedal, seconds, distance, brakeLatched) => {
    if (!ready) {
        ready = true;
        loading.remove();
        for (const button of buttons) button.disabled = false;
        car.setAttribute("visibility", "visible");
        showStatus();
    }
    if (stopped !== brakeLatched) {
        stopped = brakeLatched;
        showStatus();
    }
    car.setAttribute("transform", `translate(${x} ${z}) rotate(${-yaw * degrees})`);
    if (!stopped) timeLap(x, z, yaw, seconds, distance);
    speedTrend(seconds, speed);
    byId("speed").textContent = speed.toFixed(1);
    byId("steering").textContent = steering.toFixed(1) + "°";
    byId("pedal").textContent = pedal.toFixed(2);
    byId("rack").style.transform = `scaleX(${-steering / steeringLock})`;
    byId("throttle").style.transform = `scaleX(${pedal})`;
    byId("throttle").classList.toggle("braking", pedal < 0);
};

window.racingPaused = value => {
    paused = value;
    byId("pauseText").textContent = paused ? "Resume" : "Pause";
    byId("pauseIcon").setAttribute("d", paused ? "M3 2v12l10-6z" : "M5 2v12M11 2v12");
    showStatus();
};

canvas.addEventListener("contextmenu", event => event.preventDefault());
for (const button of buttons) {
    button.addEventListener("click", () => {
        canvas.focus({ preventScroll: true });
        window.racingControl(button.dataset.action);
    });
}

try {
    if (!navigator.gpu || !await navigator.gpu.requestAdapter()) {
        throw Error("WebGPU is unavailable. Use a WebGPU browser on localhost or HTTPS with GPU acceleration.");
    }
    const { default: init, racingControl } = await import("./racing.js");
    canvas.focus({ preventScroll: true });
    await init();
    window.racingControl = racingControl;
} catch (error) {
    status.textContent = "Unavailable";
    status.className = "stopped";
    loading.setAttribute("role", "alert");
    loading.textContent = error.message || String(error);
    console.error(error);
}
