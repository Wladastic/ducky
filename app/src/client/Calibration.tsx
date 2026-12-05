import { useEffect, useRef, useState } from "react";
import { ExternalLink, Play, Square } from "lucide-react";
import { CALIB_ID, CALIB_JOINTS, pulseUs, type DuckStatus, type PlayStatus } from "../shared/contracts.ts";
import { api } from "./api.ts";

const homeAngles = () => Object.fromEntries(CALIB_JOINTS.map((j) => [j.joint, j.home]));

/** One slider per servo; the duck hangs in the simulation and follows. Later the same sliders drive the real duck. */
export function CalibrationTab({ status, onStatus }: { status?: PlayStatus; onStatus: (s: PlayStatus) => void }) {
  const [angles, setAngles] = useState<Record<string, number>>(homeAngles);
  const [error, setError] = useState<string>();
  const [viewerKey, setViewerKey] = useState(0);
  const pending = useRef<Record<string, ReturnType<typeof setTimeout>>>({});
  // the real duck over Wi-Fi (firmware/trunk): the sliders move its servos too while "live" is on
  const [host, setHost] = useState(() => localStorage.getItem("duckHost") ?? "ducky.local");
  const [live, setLive] = useState(false);
  const [duck, setDuck] = useState<DuckStatus>();
  const [duckError, setDuckError] = useState<string>();
  useEffect(() => {
    if (!live) { setDuck(undefined); return; }
    let alive = true;
    const poll = () => api.duckStatus(host)
      .then((s) => { if (alive) { setDuck(s); setDuckError(undefined); } })
      .catch((e: Error) => alive && setDuckError(e.message));
    void poll();
    const t = setInterval(poll, 2000);
    return () => { alive = false; clearInterval(t); };
  }, [live, host]);
  const duckCmd = (cmd: "home" | "off" | "save") => void api.duckCmd(host, cmd).catch((e: Error) => setDuckError(e.message));
  const mine = status?.policyId === CALIB_ID;
  const running = mine && status?.state === "running";
  const busy = mine && (status?.state === "starting" || status?.state === "running" || status?.state === "stopping");
  useEffect(() => { if (running) setViewerKey((k) => k + 1); }, [running, status?.startedAt]);

  const start = () => {
    setError(undefined);
    setAngles(homeAngles());
    api.calibStart().then(onStatus).catch((e: Error) => setError(e.message));
  };
  const stop = () => api.stop().then(onStatus).catch((e: Error) => setError(e.message));
  const set = (joint: string, deg: number) => {
    setAngles((a) => ({ ...a, [joint]: deg }));
    clearTimeout(pending.current[joint]); // at most one message per joint every 40 ms while dragging
    pending.current[joint] = setTimeout(() => {
      if (running) void api.calibJoint(joint, deg).catch((e: Error) => setError(e.message));
      if (live) void api.duckJoint(host, joint, deg).catch((e: Error) => setDuckError(e.message));
    }, 40);
  };
  const preset = (p: "home" | "centre") => {
    setAngles(p === "home" ? homeAngles() : Object.fromEntries(CALIB_JOINTS.map((j) => [j.joint, 0])));
    if (running) void api.calibPreset(p).catch((e: Error) => setError(e.message));
    if (live) {
      if (p === "home") duckCmd("home");
      else for (const j of CALIB_JOINTS) void api.duckJoint(host, j.joint, 0).catch((e: Error) => setDuckError(e.message));
    }
  };

  return (
    <main className="sim calib">
      <aside>
        <div className="aside-head">
          <span>Servos (PCA9685 channel · joint)</span>
          {busy ? (
            <button className="stop" onClick={stop}><Square size={14} /> Stop</button>
          ) : (
            <button className="play" disabled={status?.state === "stopping"} onClick={start}><Play size={14} /> Start</button>
          )}
        </div>
        <div className="calib-presets">
          <button onClick={() => preset("home")}>Standing pose</button>
          <button onClick={() => preset("centre")}>All to servo centre (1500 µs)</button>
        </div>
        <div className="duck-live">
          <label><input type="checkbox" checked={live} onChange={(e) => setLive(e.target.checked)} /> Real duck (Wi-Fi)</label>
          <input value={host} onChange={(e) => { setHost(e.target.value); localStorage.setItem("duckHost", e.target.value); }} />
          {live && (
            <>
              <button onClick={() => duckCmd("off")}>All limp</button>
              <button onClick={() => duckCmd("save")}>Save trims</button>
              <span className="muted">
                {duckError ? duckError : duck ? `battery ${duck.battery_v.toFixed(2)} V · PCA9685 ${duck.pca ? "ok" : "missing"} · IMU ${duck.imu ? "ok" : "missing"}` : "connecting …"}
              </span>
            </>
          )}
        </div>
        {CALIB_JOINTS.map((j) => {
          const deg = angles[j.joint] ?? 0;
          return (
            <div key={j.joint} className="calib-row">
              <div className="calib-label">
                <span className="muted">{j.channel}</span> {j.label}{!j.sim && <span className="muted"> (not in the sim)</span>}
              </div>
              <input type="range" min={j.min} max={j.max} step={0.5} value={deg} onChange={(e) => set(j.joint, Number(e.target.value))} />
              <span className="calib-value">{deg.toFixed(1)}° · {pulseUs(deg)} µs</span>
            </div>
          );
        })}
        <p className="hint">0° = servo centre (1500 µs). The duck hangs in the air, so the legs move freely. With "Real duck"
          on, the sliders also move the real servos (trunk firmware, http://ducky.local); a servo stays limp until its slider moves.</p>
      </aside>
      <section className="viewer">
        <div className="viewer-bar">
          <span className={`dot ${mine ? status?.state ?? "idle" : "idle"}`} />
          <span>Calibration view: {mine ? status?.state : "not started"}</span>
          {running && <a href={status.viewerUrl} target="_blank" rel="noreferrer"><ExternalLink size={14} /> in browser</a>}
        </div>
        {error && <div className="error">{error}</div>}
        {running ? (
          <iframe key={viewerKey} src={status.viewerUrl} title="Calibration" />
        ) : (
          <div className="placeholder">{mine && status?.state === "starting" ? "Loading, about 20–40 s …" : "Start the calibration view on the left."}</div>
        )}
        {mine && <pre className="log">{status?.log.slice(-20).join("\n")}</pre>}
      </section>
    </main>
  );
}
