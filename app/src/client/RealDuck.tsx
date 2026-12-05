import { useEffect, useRef, useState } from "react";
import { VOICE_MOODS, VOICE_NAMES, type DuckStatus } from "../shared/contracts.ts";
import { api } from "./api.ts";

/** The real duck over Wi-Fi (firmware): status, walk on/off, W A S D / Q E while walking, sounds, head camera. */
export function RealDuckTab() {
  const [host, setHost] = useState(() => localStorage.getItem("duckHost") ?? "ducky.local");
  const [camHost, setCamHost] = useState(() => localStorage.getItem("duckCamHost") ?? "ducky-cam.local");
  const [st, setSt] = useState<DuckStatus>();
  const [error, setError] = useState<string>();
  const [cam, setCam] = useState(false);
  const [phrase, setPhrase] = useState("hallo ducky");
  const [mood, setMood] = useState<string>("happy");
  const keys = useRef(new Set<string>());

  useEffect(() => {
    let alive = true;
    const poll = () => api.duckStatus(host).then((s) => { if (alive) { setSt(s); setError(undefined); } })
      .catch((e: Error) => alive && setError(e.message));
    void poll();
    const t = setInterval(poll, 1000);
    return () => { alive = false; clearInterval(t); };
  }, [host]);

  // keys -> walking command, sent 5x a second while the policy runs (the duck stops after 1 s without one)
  const walking = !!st?.walk?.on;
  useEffect(() => {
    if (!walking) return;
    const down = (e: KeyboardEvent) => {
      if (e.target instanceof HTMLInputElement) return;
      keys.current.add(e.key.toLowerCase());
    };
    const up = (e: KeyboardEvent) => keys.current.delete(e.key.toLowerCase());
    window.addEventListener("keydown", down);
    window.addEventListener("keyup", up);
    const t = setInterval(() => {
      const k = keys.current, fast = k.has("shift");
      const vx = k.has("w") ? (fast ? 0.35 : 0.2) : k.has("s") ? -0.15 : 0;
      const vy = k.has("q") ? 0.2 : k.has("e") ? -0.2 : 0;
      const wz = k.has("a") ? 1.2 : k.has("d") ? -1.2 : 0;
      void api.duckMove(host, vx, vy, wz).catch(() => undefined);
    }, 200);
    return () => { window.removeEventListener("keydown", down); window.removeEventListener("keyup", up); clearInterval(t); keys.current.clear(); };
  }, [walking, host]);

  const cmd = (c: "home" | "off" | "walk_on" | "walk_off" | "brain_on" | "brain_off" | "standup" | "groove_on" | "groove_off") =>
    void api.duckCmd(host, c).catch((e: Error) => setError(e.message));
  const voice = (v: { name?: string; say?: string; mood?: string }) => void api.duckVoice(host, v).catch((e: Error) => setError(e.message));
  const brainOn = !!st?.brain && st.brain.mode !== "off";
  const vec = (v?: number[]) => (v ?? []).map((x) => x.toFixed(2)).join(", ");

  return (
    <main className="sim">
      <aside>
        <div className="aside-head"><span>Real duck (Wi-Fi)</span></div>
        <label className="muted">Trunk <input value={host} onChange={(e) => { setHost(e.target.value); localStorage.setItem("duckHost", e.target.value); }} /></label>
        {error ? <p className="error">{error}</p> : !st ? <p className="muted">connecting …</p> : (
          <div className="card">
            <p>Battery {st.battery_v.toFixed(2)} V · PCA9685 {st.pca ? "ok" : "missing"} · IMU {st.imu ? "ok" : "missing"}</p>
            <p>Gravity (trunk) {vec(st.gravity_trunk)} · Wi-Fi {st.wifi.mode} {st.wifi.rssi} dBm</p>
            <p>Walk: {st.walk?.on ? `on, ${st.walk.ms.toFixed(1)} ms per step, command ${vec(st.walk.cmd)}` : st.walk?.pending ? "going to the stand pose …" : "off"}
              {st.walk?.stopped ? ` (stopped: ${st.walk.stopped})` : ""}</p>
            <p>Distance: {Object.entries(st.tof ?? {}).map(([k, v]) => `${k} ${v === null ? "no sensor" : v < 0 ? "free" : `${v} mm`}`).join(" · ") || "–"}</p>
            <p>Head board: {st.head && st.head.seen_ms_ago >= 0 && st.head.seen_ms_ago < 5000 ? st.head.last : "not seen"}</p>
            <p>Camera: {Object.entries(st.camera ?? {}).map(([k, v]) => `${k} ${v ? `${v.bearing > 0 ? "right" : "left"} ${Math.abs(v.bearing).toFixed(2)}, size ${v.size.toFixed(2)}` : "–"}`).join(" · ") || "–"}
              {" "}· Music: {st.music?.on ? `${st.music.bpm.toFixed(0)} BPM` : "none"}</p>
            {st.brain && <p>Brain: {st.brain.mode}{st.brain.mode !== "off" ? ` · energy ${st.brain.energy.toFixed(2)} · joy ${st.brain.joy.toFixed(2)}` : ""}</p>}
          </div>
        )}
        <div className="calib-presets">
          {walking ? <button onClick={() => cmd("walk_off")}>Stop walking</button> : <button onClick={() => cmd("walk_on")}>Walk</button>}
          <button onClick={() => cmd("home")}>Stand pose</button>
          <button onClick={() => cmd("off")}>All limp</button>
          <button onClick={() => cmd("standup")}>Stand up</button>
          {brainOn ? <button onClick={() => cmd("brain_off")}>Brain off</button> : <button onClick={() => cmd("brain_on")}>Live on his own</button>}
        </div>
        <p className="hint">While walking: W/S forward/back (Shift faster), A/D turn, Q/E sideways. No key: he stands. Falls over: he gets up (StandUp policy) and walks on.
          "Live on his own": explores, plays with toys, greets you, dances to music, sleeps when tired.
          Calibrate first (Calibrate tab, "Real duck"): trims, directions, IMU mounting – see firmware/README.md.</p>
        <div className="aside-head"><span>Voice (computed on the duck)</span></div>
        <div className="calib-presets">
          {VOICE_NAMES.map((n) => <button key={n} onClick={() => voice({ name: n })}>{n}</button>)}
        </div>
        <div className="calib-presets">
          <input value={phrase} onChange={(e) => setPhrase(e.target.value)} />
          <select value={mood} onChange={(e) => setMood(e.target.value)}>{VOICE_MOODS.map((m) => <option key={m}>{m}</option>)}</select>
          <button onClick={() => voice({ say: phrase, mood })}>Say</button>
        </div>
        {!!st?.sounds.length && (
          <>
            <div className="aside-head"><span>Sounds</span></div>
            <div className="calib-presets">
              {st.sounds.map((n) => <button key={n} onClick={() => void api.duckSound(host, n).catch((e: Error) => setError(e.message))}>{n}</button>)}
            </div>
          </>
        )}
      </aside>
      <section className="viewer">
        <div className="viewer-bar">
          <label><input type="checkbox" checked={cam} onChange={(e) => setCam(e.target.checked)} /> Head camera</label>
          <input value={camHost} onChange={(e) => { setCamHost(e.target.value); localStorage.setItem("duckCamHost", e.target.value); }} />
        </div>
        {cam && <img className="cam" src={`http://${camHost}/stream`} alt="head camera" />}
        <DuckMonitor host={host} />
      </section>
    </main>
  );
}

/** Serial monitor over Wi-Fi: polls the trunk's /api/log every second; the input runs console commands. */
function DuckMonitor({ host }: { host: string }) {
  const [text, setText] = useState("");
  const [error, setError] = useState<string>();
  const [line, setLine] = useState("");
  const next = useRef(0);
  const box = useRef<HTMLPreElement>(null);
  useEffect(() => {
    let alive = true;
    next.current = 0;
    setText("");
    const poll = () => api.duckLog(host, next.current).then((r) => {
      if (!alive) return;
      if (r.next < next.current) setText("");  // the duck restarted
      next.current = r.next;
      setError(undefined);
      if (r.text) setText((t) => (t + r.text).slice(-60000));
    }).catch((e: Error) => alive && setError(e.message));
    void poll();
    const t = setInterval(poll, 1000);
    return () => { alive = false; clearInterval(t); };
  }, [host]);
  useEffect(() => {
    const el = box.current;
    if (el && el.scrollHeight - el.scrollTop - el.clientHeight < 80) el.scrollTop = el.scrollHeight;
  }, [text]);
  const send = () => {
    if (!line.trim()) return;
    void api.duckConsole(host, line.trim()).catch((e: Error) => setError(e.message));
    setLine("");
  };
  return (
    <div className="duck-monitor">
      <div className="viewer-bar">
        <span>Monitor ({host})</span>
        {error && <span className="error">{error}</span>}
        <button onClick={() => setText("")}>Clear</button>
      </div>
      <pre ref={box}>{text || "waiting for output …"}</pre>
      <form onSubmit={(e) => { e.preventDefault(); send(); }}>
        <input value={line} onChange={(e) => setLine(e.target.value)} placeholder="console command, e.g. status" />
        <button type="submit">Send</button>
      </form>
    </div>
  );
}
