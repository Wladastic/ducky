import { useCallback, useEffect, useState } from "react";
import { Box, ClipboardList, Cpu, Terminal, Dumbbell, ExternalLink, Gamepad2, Play, Plug, RefreshCw, Square, Wrench } from "lucide-react";
import { FULL_SIM_ID, SIM_ACTIONS, SIM_KEYS, SIM_SLOTS, type PlayStatus, type Policy, type SimAction, type SimWorld } from "../shared/contracts.ts";
import { api } from "./api.ts";
import { TrainingTab } from "./Training.tsx";
import { AssemblyTab } from "./Assembly.tsx";
import { CalibrationTab } from "./Calibration.tsx";
import { StatusTab, WiringTab } from "./Status.tsx";
import { RealDuckTab } from "./RealDuck.tsx";
import { ControlTab } from "./Control.tsx";

type Tab = "sim" | "train" | "parts" | "esp" | "control" | "calib" | "wiring" | "status";

const STATE_LABEL: Record<PlayStatus["state"], string> = {
  idle: "ready", starting: "starting …", running: "running", stopping: "stopping …", exited: "exited",
};

function checkpointLabel(path: string, policy: Policy): string {
  const c = policy.checkpoints.find((x) => x.path === path);
  return c ? `${c.run} · ${c.iteration}` : path;
}

const ACTION_LABEL: Record<SimAction, string> = {
  walk: "Walk", sneak: "Sneak", sit: "Sit down", stand: "Stand up", dance: "Dance", roll: "Forward roll",
  kick: "Kick", push: "Push", reset: "Reset", look: "Look around", stopnav: "Stop going", clearmap: "Clear map",
};

/** Keys drive the duck while the full simulation runs (not while typing in a field). */
function useSimKeys(enabled: boolean): void {
  useEffect(() => {
    if (!enabled) return;
    const held = new Set<string>();
    const handler = (down: boolean) => (e: KeyboardEvent) => {
      const key = e.key === "Shift" ? "shift" : e.key.toLowerCase();
      if (!(SIM_KEYS as readonly string[]).includes(key)) return;
      if (e.target instanceof HTMLInputElement || e.target instanceof HTMLSelectElement || e.target instanceof HTMLTextAreaElement) return;
      e.preventDefault();
      if (down) held.add(key); else held.delete(key);
      void api.simKey(key, down, key === "shift" ? undefined : e.shiftKey).catch(() => undefined);
    };
    const onDown = handler(true), onUp = handler(false);
    const release = () => { for (const k of held) void api.simKey(k, false).catch(() => undefined); held.clear(); };
    window.addEventListener("keydown", onDown);
    window.addEventListener("keyup", onUp);
    window.addEventListener("blur", release);
    return () => {
      window.removeEventListener("keydown", onDown);
      window.removeEventListener("keyup", onUp);
      window.removeEventListener("blur", release);
      release();
    };
  }, [enabled]);
}

export function App() {
  // #train, #parts … open a tab directly
  const [tab, setTab] = useState<Tab>(() => (["sim", "train", "parts", "esp", "control", "calib", "wiring", "status"].includes(location.hash.slice(1)) ? location.hash.slice(1) as Tab : "sim"));
  const [policies, setPolicies] = useState<Policy[]>([]);
  const [status, setStatus] = useState<PlayStatus>();
  const [picked, setPicked] = useState<Record<string, string>>({});
  const [error, setError] = useState<string>();
  const [viewerKey, setViewerKey] = useState(0);
  const [slotPick, setSlotPick] = useState<Record<string, string>>({});

  const loadPolicies = useCallback(() => {
    api.policies().then(setPolicies).catch((e: Error) => setError(e.message));
  }, []);

  useEffect(loadPolicies, [loadPolicies]);
  useEffect(() => {
    let alive = true;
    const tick = () => api.status().then((s) => alive && setStatus(s)).catch(() => undefined);
    tick();
    const id = setInterval(tick, 1000);
    return () => { alive = false; clearInterval(id); };
  }, []);

  // reload the viewer frame once the simulator is up
  const running = status?.state === "running";
  useEffect(() => { if (running) setViewerKey((k) => k + 1); }, [running, status?.startedAt]);
  useEffect(() => setSlotPick({}), [status?.startedAt]); // a new simulation starts with its defaults

  const start = (p: Policy) => {
    setError(undefined);
    api.play({ policyId: p.id, checkpoint: picked[p.id] ?? p.defaultCheckpoint })
      .then(setStatus).catch((e: Error) => setError(e.message));
  };
  const stop = () => api.stop().then(setStatus).catch((e: Error) => setError(e.message));
  const startFull = (world: SimWorld) => {
    setError(undefined);
    api.fullSim(world).then(setStatus).catch((e: Error) => setError(e.message));
  };
  const act = (a: SimAction) => api.simAction(a).catch((e: Error) => setError(e.message));
  const fullSim = status?.policyId === FULL_SIM_ID;
  const active = policies.find((p) => p.id === status?.policyId);
  const busy = status?.state === "starting" || status?.state === "running" || status?.state === "stopping";
  useSimKeys(tab === "sim" && fullSim && running);

  return (
    <div className="app">
      <header>
        <h1>🦆 Duck Menu</h1>
        <nav>
          <button className={tab === "sim" ? "on" : ""} onClick={() => setTab("sim")}><Gamepad2 size={16} /> Simulation</button>
          <button className={tab === "train" ? "on" : ""} onClick={() => setTab("train")}><Dumbbell size={16} /> Training</button>
          <button className={tab === "parts" ? "on" : ""} onClick={() => setTab("parts")}><Box size={16} /> Parts 3D</button>
          <button className={tab === "esp" ? "on" : ""} onClick={() => setTab("esp")}><Cpu size={16} /> Real duck</button>
          <button className={tab === "control" ? "on" : ""} onClick={() => setTab("control")}><Terminal size={16} /> Control</button>
          <button className={tab === "calib" ? "on" : ""} onClick={() => setTab("calib")}><Wrench size={16} /> Calibrate</button>
          <button className={tab === "wiring" ? "on" : ""} onClick={() => setTab("wiring")}><Plug size={16} /> Wiring</button>
          <button className={tab === "status" ? "on" : ""} onClick={() => setTab("status")}><ClipboardList size={16} /> Status</button>
        </nav>
      </header>

      {tab === "sim" && (
        <main className="sim">
          <aside>
            <div className="aside-head">
              <span>Policies (MF90, no feedback)</span>
              <button className="icon" title="Reload" onClick={loadPolicies}><RefreshCw size={14} /></button>
            </div>
            <div className={`card full ${fullSim && busy ? "active" : ""}`}>
              <div className="card-head">
                <strong>Ducky (full simulation)</strong>
                {fullSim && busy ? (
                  <button className="stop" onClick={stop}><Square size={14} /> Stop</button>
                ) : (
                  <span className="buttons">
                    <button className="play" disabled={status?.state === "stopping"} onClick={() => startFull("flat")}><Play size={14} /> Start</button>
                    <button className="play" disabled={status?.state === "stopping"} onClick={() => startFull("apartment")} title="70 m² flat with rooms, doors and furniture">
                      <Play size={14} /> In the flat
                    </button>
                  </span>
                )}
              </div>
              <p>All policies in one duck: drive with W A S D (Q/E sideways, Shift faster), buttons for sit, dance, roll, kick.
                Gets up by himself after a fall.</p>
            </div>
            {policies.map((p) => {
              const isActive = status?.policyId === p.id && busy;
              return (
                <div key={p.id} className={`card ${isActive ? "active" : ""}`}>
                  <div className="card-head">
                    <strong>{p.name}</strong>
                    {isActive ? (
                      <button className="stop" onClick={stop}><Square size={14} /> Stop</button>
                    ) : (
                      <button className="play" disabled={!p.checkpoints.length || status?.state === "stopping"} onClick={() => start(p)}>
                        <Play size={14} /> Start
                      </button>
                    )}
                  </div>
                  <p>{p.description}</p>
                  {p.hint && <p className="hint">{p.hint}</p>}
                  {p.checkpoints.length ? (
                    <select value={picked[p.id] ?? p.defaultCheckpoint} onChange={(e) => setPicked({ ...picked, [p.id]: e.target.value })}>
                      {p.checkpoints.map((c) => (
                        <option key={c.path} value={c.path}>
                          {c.run} · {c.iteration}{c.path === p.defaultCheckpoint ? " (default)" : ""}
                        </option>
                      ))}
                    </select>
                  ) : (
                    <p className="hint">Not trained yet.</p>
                  )}
                </div>
              );
            })}
          </aside>
          <section className="viewer">
            <div className="viewer-bar">
              <span className={`dot ${status?.state ?? "idle"}`} />
              <span>
                {active ? `${active.name}: ` : fullSim ? "Ducky: " : ""}{STATE_LABEL[status?.state ?? "idle"]}
                {status?.state === "exited" && status.exitCode ? ` (code ${status.exitCode})` : ""}
              </span>
              {active && status?.checkpoint && <span className="muted">{checkpointLabel(status.checkpoint, active)}</span>}
              {running && (
                <a href={status.viewerUrl} target="_blank" rel="noreferrer"><ExternalLink size={14} /> in browser</a>
              )}
            </div>
            {error && <div className="error">{error}</div>}
            {fullSim && running && (
              <div className="sim-controls">
                {SIM_ACTIONS.map((a) => <button key={a} onClick={() => act(a)}>{ACTION_LABEL[a]}</button>)}
                <span className="muted">W A S D drive · Q/E sideways · Shift faster · click on the floor: he walks there</span>
              </div>
            )}
            {fullSim && running && (
              <div className="sim-slots">
                {Object.entries(SIM_SLOTS).map(([slot, { label, policies: ids }]) => {
                  const options = policies.filter((p) => ids.includes(p.id))
                    .flatMap((p) => p.checkpoints.map((c) => ({ value: `${p.id}|${c.path}`, text: `${p.name} · ${c.run.slice(0, 16)} · ${c.iteration}` })));
                  return (
                    <label key={slot}>{label}
                      <select value={slotPick[slot] ?? ""} onChange={(e) => {
                        const [policyId, checkpoint] = e.target.value.split("|");
                        setSlotPick({ ...slotPick, [slot]: e.target.value });
                        void api.simPolicy(slot, policyId, checkpoint).catch((err: Error) => setError(err.message));
                      }}>
                        <option value="" disabled>as started</option>
                        {options.map((o) => <option key={o.value} value={o.value}>{o.text}</option>)}
                      </select>
                    </label>
                  );
                })}
              </div>
            )}
            {running ? (
              <iframe key={viewerKey} src={status.viewerUrl} title="Simulation" />
            ) : (
              <div className="placeholder">
                {status?.state === "starting" ? "Loading the simulation, this takes about 20–40 s …" : "Start a policy on the left."}
              </div>
            )}
            <pre className="log">{status?.log.slice(-40).join("\n")}</pre>
          </section>
        </main>
      )}

      {tab === "train" && <TrainingTab policies={policies} onChange={loadPolicies} />}

      {tab === "parts" && <AssemblyTab />}

      {tab === "esp" && <RealDuckTab />}

      {tab === "control" && <ControlTab />}

      {tab === "calib" && <CalibrationTab status={status} onStatus={setStatus} />}

      {tab === "wiring" && <WiringTab />}

      {tab === "status" && <StatusTab />}
    </div>
  );
}
