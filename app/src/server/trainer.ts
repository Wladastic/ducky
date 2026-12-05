import { spawn, type ChildProcess } from "node:child_process";
import { createWriteStream, mkdirSync } from "node:fs";
import { basename, dirname, join } from "node:path";
import type { TrainProgress, TrainRequest, Training } from "../shared/contracts.ts";
import { config } from "./config.ts";

const MAX_LOG = 300;
const trainings = new Map<string, Training>();
const procs = new Map<string, ChildProcess>();

export function trainCommand(task: string, req: TrainRequest): string[] {
  const args = [
    "run", "train", task,
    "--env.scene.num-envs", String(req.envs),
    "--agent.max-iterations", String(req.iterations),
    "--gpu-ids", `[${req.gpu}]`,
  ];
  if (req.checkpoint) {
    // rsl_rl resumes from <experiment>/<run>/<file>; the new run goes into the same experiment
    args.push("--agent.resume", "True", "--agent.load-run", basename(dirname(req.checkpoint)),
      "--agent.load-checkpoint", basename(req.checkpoint));
  }
  return args;
}

const NUMBER = {
  meanReward: /Mean reward:\s*(-?[\d.]+)/,
  episodeLength: /Mean episode length:\s*([\d.]+)/,
  iterationTime: /Iteration time:\s*([\d.]+)s/,
};

/** Fold one rsl_rl log line into the progress. */
export function parseLine(line: string, p: TrainProgress): void {
  const it = /Learning iteration (\d+)\/(\d+)/.exec(line);
  if (it) {
    p.iteration = Number(it[1]);
    p.total = Number(it[2]);
    return;
  }
  for (const [key, re] of Object.entries(NUMBER)) {
    const m = re.exec(line);
    if (m) (p as Record<string, number>)[key] = Number(m[1]);
  }
  const eta = /ETA:\s*([\d:]+)/.exec(line);
  if (eta) p.eta = eta[1];
  const dir = /Logging experiment in directory:\s*(\S+)/.exec(line);
  if (dir) p.runDir = dir[1];
}

function logDir(): string {
  const day = new Date().toISOString().slice(0, 10);
  const dir = join(config.dailyDir, day, "duck-menu-trainings");
  mkdirSync(dir, { recursive: true });
  return dir;
}

export function listTrainings(): Training[] {
  return [...trainings.values()]
    .map((t) => ({ ...t, log: t.log.slice(-60) }))
    .sort((a, b) => b.startedAt - a.startedAt);
}

export function runningOnGpu(gpu: number): Training | undefined {
  return [...trainings.values()].find((t) => t.gpu === gpu && (t.state === "running" || t.state === "stopping"));
}

export function startTraining(req: TrainRequest, policyId: string, task: string): Training {
  const id = `${Date.now().toString(36)}-${policyId}`;
  const stamp = new Date().toTimeString().slice(0, 8).replace(/:/g, "-");
  const logPath = join(logDir(), `${policyId}_${stamp}.log`);
  const args = trainCommand(task, req);
  const t: Training = {
    id, policyId, task, gpu: req.gpu, iterations: req.iterations, envs: req.envs, checkpoint: req.checkpoint,
    logPath, startedAt: Date.now(), state: "running", progress: {}, log: [`$ uv ${args.join(" ")}`],
  };
  trainings.set(id, t);
  const file = createWriteStream(logPath);
  file.write(`$ uv ${args.join(" ")}\n`);
  // own process group so stop reaches python; the PID stays here as the kill path
  const proc = spawn("uv", args, { cwd: config.rlDir, detached: true, stdio: ["ignore", "pipe", "pipe"] });
  procs.set(id, proc);
  let partial = "";
  const onData = (d: Buffer) => {
    file.write(d);
    const text = partial + d.toString();
    const lines = text.split(/\r?\n/);
    partial = lines.pop() ?? "";
    for (const raw of lines) {
      const line = raw.replace(/\x1b\[[0-9;]*m/g, "");
      if (!line.trim()) continue;
      parseLine(line, t.progress);
      t.log.push(line);
    }
    if (t.log.length > MAX_LOG) t.log.splice(0, t.log.length - MAX_LOG);
  };
  proc.stdout?.on("data", onData);
  proc.stderr?.on("data", onData);
  proc.on("error", (err) => t.log.push(`error: ${err.message}`));
  proc.on("exit", (code) => {
    file.end();
    procs.delete(id);
    t.exitCode = code;
    t.state = t.state === "stopping" ? "stopped" : code === 0 ? "done" : "failed";
  });
  return t;
}

export async function stopTraining(id: string): Promise<void> {
  const proc = procs.get(id);
  const t = trainings.get(id);
  if (!proc || !t || proc.pid === undefined) return;
  t.state = "stopping";
  const exited = new Promise<void>((resolve) => proc.once("exit", () => resolve()));
  // SIGINT lets rsl_rl finish the current iteration; checkpoints are saved every few hundred
  try { process.kill(-proc.pid, "SIGINT"); } catch { /* gone */ }
  const timer = setTimeout(() => { try { process.kill(-proc.pid!, "SIGKILL"); } catch { /* gone */ } }, 15_000);
  await exited;
  clearTimeout(timer);
}

export function activeTrainingCount(): number {
  return procs.size;
}

export async function stopAllTrainings(): Promise<void> {
  await Promise.all([...procs.keys()].map(stopTraining));
}

export function killAllTrainingsSync(): void {
  for (const proc of procs.values()) {
    if (proc.pid !== undefined) try { process.kill(-proc.pid, "SIGKILL"); } catch { /* gone */ }
  }
}
