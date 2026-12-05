import { useEffect, useMemo, useState } from "react";
import { Play, Square } from "lucide-react";
import type { GpuInfo, Policy, Training } from "../shared/contracts.ts";
import { api } from "./api.ts";

const STATE_LABEL: Record<Training["state"], string> = {
  running: "running", stopping: "stopping …", done: "done", failed: "failed", stopped: "stopped",
};

function short(path: string): string {
  const parts = path.split("/");
  return parts.slice(-2).join(" · ").replace("model_", "");
}

export function TrainingTab({ policies, onChange }: { policies: Policy[]; onChange: () => void }) {
  const [policyId, setPolicyId] = useState("");
  const [mode, setMode] = useState<"continue" | "new">("continue");
  const [checkpoint, setCheckpoint] = useState("");
  const [iterations, setIterations] = useState(1500);
  const [envs, setEnvs] = useState(3072);
  const [gpu, setGpu] = useState(0);
  const [gpus, setGpus] = useState<GpuInfo[]>([]);
  const [trainings, setTrainings] = useState<Training[]>([]);
  const [error, setError] = useState<string>();
  const [openLog, setOpenLog] = useState<string>();

  const policy = useMemo(() => policies.find((p) => p.id === policyId) ?? policies[0], [policies, policyId]);
  useEffect(() => { if (policy) setCheckpoint(policy.defaultCheckpoint ?? ""); }, [policy]);

  useEffect(() => {
    let alive = true;
    const tick = () => {
      api.trainings().then((t) => alive && setTrainings(t)).catch(() => undefined);
      api.gpus().then((g) => alive && setGpus(g)).catch(() => undefined);
    };
    tick();
    const id = setInterval(tick, 2000);
    return () => { alive = false; clearInterval(id); };
  }, []);

  const busyGpus = new Set(trainings.filter((t) => t.state === "running" || t.state === "stopping").map((t) => t.gpu));
  const start = () => {
    if (!policy) return;
    setError(undefined);
    api.train({
      policyId: policy.id, iterations, envs, gpu,
      checkpoint: mode === "continue" && checkpoint ? checkpoint : undefined,
    }).then(() => { onChange(); return api.trainings().then(setTrainings); })
      .catch((e: Error) => setError(e.message));
  };
  const stop = (id: string) => api.stopTraining(id).then((t) => { setTrainings(t); onChange(); }).catch((e: Error) => setError(e.message));

  return (
    <main className="train">
      <section className="train-form">
        <h2>New training</h2>
        <label>Policy
          <select value={policy?.id ?? ""} onChange={(e) => setPolicyId(e.target.value)}>
            {policies.map((p) => <option key={p.id} value={p.id}>{p.name}</option>)}
          </select>
        </label>
        <div className="radio">
          <label><input type="radio" checked={mode === "continue"} disabled={!policy?.checkpoints.length}
            onChange={() => setMode("continue")} /> continue</label>
          <label><input type="radio" checked={mode === "new" || !policy?.checkpoints.length}
            onChange={() => setMode("new")} /> from scratch</label>
        </div>
        {mode === "continue" && policy?.checkpoints.length ? (
          <label>From checkpoint
            <select value={checkpoint} onChange={(e) => setCheckpoint(e.target.value)}>
              {policy.checkpoints.map((c) => (
                <option key={c.path} value={c.path}>{c.run} · {c.iteration}{c.path === policy.defaultCheckpoint ? " (default)" : ""}</option>
              ))}
            </select>
          </label>
        ) : null}
        <div className="row">
          <label>Iterations
            <input type="number" min={1} step={100} value={iterations} onChange={(e) => setIterations(Number(e.target.value))} />
          </label>
          <label>Environments
            <input type="number" min={64} step={512} value={envs} onChange={(e) => setEnvs(Number(e.target.value))} />
          </label>
        </div>
        <label>GPU
          <select value={gpu} onChange={(e) => setGpu(Number(e.target.value))}>
            {(gpus.length ? gpus : [{ cuda: 0, name: "RTX 4080", usedMiB: 0, totalMiB: 0 }, { cuda: 1, name: "RTX 5060 Ti", usedMiB: 0, totalMiB: 0 }])
              .map((g) => (
                <option key={g.cuda} value={g.cuda}>
                  {g.name}{g.totalMiB ? ` · ${(g.usedMiB / 1024).toFixed(1)}/${(g.totalMiB / 1024).toFixed(0)} GB used` : ""}
                  {busyGpus.has(g.cuda) ? " · busy training" : ""}
                </option>
              ))}
          </select>
        </label>
        <p className="hint">
          The 4080 is about 1.5–1.8× faster. 3072 environments fit into 16 GB; the viewer simulation runs on the 5060 Ti.
          Logs: local_ai/daily/&lt;date&gt;/duck-menu-trainings/.
        </p>
        <button className="play" disabled={!policy || busyGpus.has(gpu)} onClick={start}><Play size={14} /> Start training</button>
        {error && <div className="error">{error}</div>}
      </section>

      <section className="train-list">
        <h2>Trainings</h2>
        {!trainings.length && <p className="hint">No trainings started from the menu yet.</p>}
        {trainings.map((t) => {
          const p = t.progress;
          const done = p.iteration !== undefined && p.total ? p.total - p.iteration : undefined;
          const frac = p.iteration !== undefined && p.total ? 1 - (done! / t.iterations) : 0;
          const name = policies.find((x) => x.id === t.policyId)?.name ?? t.policyId;
          return (
            <div key={t.id} className={`card ${t.state === "running" ? "active" : ""}`}>
              <div className="card-head">
                <strong>{name}</strong>
                <span className="muted">GPU {t.gpu} · {t.checkpoint ? `from ${short(t.checkpoint)}` : "new"} · {STATE_LABEL[t.state]}</span>
                {(t.state === "running") && <button className="stop" onClick={() => stop(t.id)}><Square size={14} /> Stop</button>}
              </div>
              <div className="bar"><div style={{ width: `${Math.max(0, Math.min(1, frac)) * 100}%` }} /></div>
              <p>
                {p.iteration !== undefined ? `Iteration ${t.iterations - (done ?? 0)} / ${t.iterations}` : "starting …"}
                {p.eta ? ` · ${p.eta} left` : ""}
                {p.iterationTime ? ` · ${p.iterationTime.toFixed(2)} s/It` : ""}
                {p.meanReward !== undefined ? ` · reward ${p.meanReward.toFixed(1)}` : ""}
                {p.episodeLength !== undefined ? ` · episode ${p.episodeLength.toFixed(0)} steps` : ""}
              </p>
              {p.runDir && <p className="hint">{p.runDir}</p>}
              <button className="icon" onClick={() => setOpenLog(openLog === t.id ? undefined : t.id)}>{openLog === t.id ? "Hide log" : "Show log"}</button>
              {openLog === t.id && <pre className="log">{t.log.slice(-40).join("\n")}</pre>}
            </div>
          );
        })}
      </section>
    </main>
  );
}
