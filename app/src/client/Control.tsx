import { useEffect, useRef, useState } from "react";
import type { ControlAction, ControlState } from "../shared/contracts.ts";
import { api } from "./api.ts";

const ACTION_LABEL: Record<ControlAction, string> = {
  flash_trunk: "Flash trunk (USB)", flash_head: "Flash head (USB)", trunk_wifi: "Trunk over Wi-Fi", sounds: "Upload sounds",
};

/** Control centre: the firmware scripts as buttons (flash, sounds) and a USB serial console. */
export function ControlTab() {
  const [st, setSt] = useState<ControlState>();
  const [error, setError] = useState<string>();
  const [port, setPort] = useState("");
  const [folder, setFolder] = useState(() => localStorage.getItem("soundFolder") ?? "");
  const logBox = useRef<HTMLPreElement>(null);

  useEffect(() => {
    let alive = true;
    const poll = () => api.control().then((s) => { if (alive) setSt(s); }).catch((e: Error) => alive && setError(e.message));
    void poll();
    const t = setInterval(poll, 700);
    return () => { alive = false; clearInterval(t); };
  }, []);

  // keep a valid port picked: the only one, or the first after a replug
  const ports = st?.ports ?? [];
  useEffect(() => {
    if (!ports.some((p) => p.path === port)) setPort(ports[0]?.path ?? "");
  }, [ports.map((p) => p.path).join(","), port]);

  const log = st?.job?.log.join("\n") ?? "";
  useEffect(() => { if (logBox.current) logBox.current.scrollTop = logBox.current.scrollHeight; }, [log]);

  const running = st?.job?.state === "running";
  const run = (action: ControlAction) => {
    setError(undefined);
    api.controlJob(action, port || undefined, action === "sounds" ? folder : undefined).then(setSt).catch((e: Error) => setError(e.message));
  };

  return (
    <main className="sim control">
      <aside>
        <div className="aside-head"><span>Boards on USB</span></div>
        {!ports.length ? <p className="muted">No board plugged in.</p> : (
          <div className="ports">
            {ports.map((p) => (
              <label key={p.path}>
                <input type="radio" name="port" checked={p.path === port} onChange={() => setPort(p.path)} />
                <span className="mono">{p.path}</span> <span className="muted">{p.name}</span>
              </label>
            ))}
          </div>
        )}
        <p className="hint">Trunk and head both show up as an Espressif USB port; with both plugged in, unplug one to see which is which.</p>

        <div className="aside-head"><span>Firmware</span></div>
        <div className="calib-presets">
          <button disabled={running || !port} onClick={() => run("flash_trunk")}>{ACTION_LABEL.flash_trunk}</button>
          <button disabled={running || !port} onClick={() => run("flash_head")}>{ACTION_LABEL.flash_head}</button>
          <button disabled={running} onClick={() => run("trunk_wifi")}>{ACTION_LABEL.trunk_wifi}</button>
        </div>
        <p className="hint">Flashing builds first (about a minute), then writes to the picked port. An open serial console on that port is closed for it.
          Trunk over Wi-Fi goes to ducky.local (needs one USB flash first).</p>

        <div className="aside-head"><span>Sounds → head (ducky-cam.local)</span></div>
        <input className="search" value={folder} placeholder="folder with sound files, e.g. ~/Music/ducky"
          onChange={(e) => { setFolder(e.target.value); localStorage.setItem("soundFolder", e.target.value); }} />
        <div className="calib-presets">
          <button disabled={running || !folder.trim()} onClick={() => run("sounds")}>{ACTION_LABEL.sounds}</button>
        </div>
        <p className="hint">Any audio files (wav, mp3, …); converted and trimmed on the way. Close the head camera view first (the head serves one request at a time). Room: about 220 s.</p>

        {running && <button className="stop" onClick={() => void api.controlStop().then(setSt)}>Stop {st?.job ? ACTION_LABEL[st.job.action] : ""}</button>}
        {error && <p className="error">{error}</p>}
      </aside>
      <section className="viewer">
        <div className="viewer-bar">
          <span>{st?.job ? `${ACTION_LABEL[st.job.action]}${st.job.port ? ` · ${st.job.port}` : ""}` : "No job yet"}</span>
          {st?.job && <span className={`job-state ${st.job.state}`}>{st.job.state}</span>}
        </div>
        <pre ref={logBox} className="control-log">{log || "Output of flashing and uploads shows here."}</pre>
        <SerialConsole port={port} st={st} onState={setSt} />
      </section>
    </main>
  );
}

function SerialConsole({ port, st, onState }: { port: string; st?: ControlState; onState: (s: ControlState) => void }) {
  const [text, setText] = useState("");
  const [line, setLine] = useState("");
  const [error, setError] = useState<string>();
  const next = useRef(0);
  const box = useRef<HTMLPreElement>(null);
  const open = !!st?.serial?.open;

  useEffect(() => {
    let alive = true;
    const poll = () => api.serialRead(next.current).then((r) => {
      if (!alive) return;
      next.current = r.next;
      if (r.text) setText((t) => (t + r.text).slice(-80000));
    }).catch(() => undefined);
    void poll();
    const t = setInterval(poll, 400);
    return () => { alive = false; clearInterval(t); };
  }, []);
  useEffect(() => {
    const el = box.current;
    if (el && el.scrollHeight - el.scrollTop - el.clientHeight < 80) el.scrollTop = el.scrollHeight;
  }, [text]);

  const send = () => {
    if (!line.trim()) return;
    api.serialSend(line.trim()).catch((e: Error) => setError(e.message));
    setLine("");
  };
  const act = (p: Promise<ControlState>) => { setError(undefined); p.then(onState).catch((e: Error) => setError(e.message)); };

  return (
    <div className="duck-monitor">
      <div className="viewer-bar">
        <span>Serial console (USB, 115200){open ? ` · ${st?.serial?.port}` : ""}</span>
        {open ? <button onClick={() => act(api.serialClose())}>Close</button>
          : <button disabled={!port} onClick={() => act(api.serialOpen(port))}>Open {port}</button>}
        <button onClick={() => setText("")}>Clear</button>
        {error && <span className="error">{error}</span>}
      </div>
      <pre ref={box}>{text || "Open the console to see what the board prints."}</pre>
      <form onSubmit={(e) => { e.preventDefault(); send(); }}>
        <input value={line} onChange={(e) => setLine(e.target.value)} disabled={!open}
          placeholder="command, e.g. status · head: music, l, v greet" />
        <button type="submit" disabled={!open}>Send</button>
      </form>
    </div>
  );
}
