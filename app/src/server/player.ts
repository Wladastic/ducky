import { spawn, type ChildProcess } from "node:child_process";
import { join } from "node:path";
import { CALIB_ID, FULL_SIM_ID, SIM_KEYS, type PlayRequest, type PlayStatus, type SimAction, type SimWorld } from "../shared/contracts.ts";
import { config } from "./config.ts";

/** One simulator at a time: they all share viser's port 8080. */
const MAX_LOG = 400;
let child: ChildProcess | undefined;
let status: PlayStatus = { state: "idle", viewerUrl: config.viewerUrl, log: [] };

/** The full simulation script lives in this repo, it runs with the RL repo's environment. */
export function fullSimCommand(device: string, repoDir: string, world: SimWorld = "flat"): string[] {
  return ["run", "python", join(repoDir, "sim", "duck_sim.py"), "--device", device, "--world", world];
}

export function playCommand(task: string, checkpoint: string | undefined, device: string): string[] {
  const args = ["run", "play", task, "--viewer", "viser", "--device", device];
  if (checkpoint) args.push("--checkpoint-file", checkpoint);
  return args;
}

function push(text: string): void {
  for (const line of text.split(/\r?\n/)) {
    if (!line.trim()) continue;
    status.log.push(line);
    // viser prints its banner once the scene is loaded
    if (status.state === "starting" && /listening \*:8080|localhost:8080/.test(line)) status.state = "running";
  }
  if (status.log.length > MAX_LOG) status.log.splice(0, status.log.length - MAX_LOG);
}

export function getStatus(): PlayStatus {
  return { ...status, log: status.log.slice(-150) };
}

export async function stopPlay(): Promise<void> {
  const proc = child;
  if (!proc || proc.exitCode !== null || proc.pid === undefined) return;
  status.state = "stopping";
  const exited = new Promise<void>((resolve) => proc.once("exit", () => resolve()));
  // uv starts python as a child: signal the whole process group
  try { process.kill(-proc.pid, "SIGINT"); } catch { /* already gone */ }
  const timer = setTimeout(() => {
    try { process.kill(-proc.pid!, "SIGKILL"); } catch { /* already gone */ }
  }, 5_000);
  await exited;
  clearTimeout(timer);
}

function launch(args: string[], policyId: string, checkpoint: string | undefined, withStdin: boolean): PlayStatus {
  status = { state: "starting", policyId, checkpoint, startedAt: Date.now(), viewerUrl: config.viewerUrl, log: [] };
  push(`$ uv ${args.join(" ")}`);
  // own process group so stop reaches python too; the PID stays here as the kill path
  const proc = spawn("uv", args, { cwd: config.rlDir, detached: true, stdio: [withStdin ? "pipe" : "ignore", "pipe", "pipe"] });
  child = proc;
  proc.stdin?.on("error", () => undefined); // python gone: writes just fail
  proc.stdout?.on("data", (d: Buffer) => push(d.toString()));
  proc.stderr?.on("data", (d: Buffer) => push(d.toString()));
  proc.on("error", (err) => push(`error: ${err.message}`));
  proc.on("exit", (code) => {
    if (child !== proc) return;
    status.state = "exited";
    status.exitCode = code;
    child = undefined;
    keys.clear();
  });
  return getStatus();
}

export async function startPlay(req: PlayRequest, task: string, checkpoint: string | undefined): Promise<PlayStatus> {
  await stopPlay();
  return launch(playCommand(task, checkpoint, req.device), req.policyId, checkpoint, false);
}

export async function startFullSim(device: string, world: SimWorld = "flat"): Promise<PlayStatus> {
  await stopPlay();
  return launch(fullSimCommand(device, config.repoDir, world), FULL_SIM_ID, undefined, true);
}

export function calibSimCommand(device: string, repoDir: string): string[] {
  return ["run", "python", join(repoDir, "sim", "calib_sim.py"), "--device", device];
}

export async function startCalibSim(device: string): Promise<PlayStatus> {
  await stopPlay();
  return launch(calibSimCommand(device, config.repoDir), CALIB_ID, undefined, true);
}

/** Slider and preset messages for the calibration view. */
export function calibSend(obj: { joints: Record<string, number> } | { preset: "home" | "centre" }): boolean {
  const stdin = child?.stdin;
  if (status.policyId !== CALIB_ID || !stdin || stdin.destroyed) return false;
  stdin.write(`${JSON.stringify(obj)}\n`);
  return true;
}

// ── keys and buttons for the full simulation ─────────────────────────────────
// Key events come from the page and from Electron (also while the viewer frame has focus); the set of held keys
// goes to python on every change and every 150 ms while one is held (python stops after 0.5 s of silence).
const keys = new Map<string, number>(); // key -> last event time
const KEY_STALE_MS = 1500; // no repeat for that long: treat as released (missed key-up)

function sendLine(obj: unknown): boolean {
  const stdin = child?.stdin;
  if (status.policyId !== FULL_SIM_ID || !stdin || stdin.destroyed) return false;
  stdin.write(`${JSON.stringify(obj)}\n`);
  return true;
}

export function heldKeys(now = Date.now()): Record<string, boolean> {
  // modifiers do not auto-repeat (X11): shift is released by its key-up or the shift flag of the next key event
  for (const [k, t] of keys) if (k !== "shift" && now - t > KEY_STALE_MS) keys.delete(k);
  return Object.fromEntries(SIM_KEYS.map((k) => [k, keys.has(k)]));
}

export function simKey(key: string, down: boolean, shift?: boolean): boolean {
  if (down) keys.set(key, Date.now()); else keys.delete(key);
  if (shift !== undefined && key !== "shift") {
    if (shift) keys.set("shift", Date.now()); else keys.delete("shift");
  }
  return sendLine({ keys: heldKeys() });
}

export function simAction(action: SimAction): boolean {
  return sendLine({ action });
}

export function simPolicy(slot: string, task: string, checkpoint: string): boolean {
  return sendLine({ policy: { slot, task, checkpoint } });
}

setInterval(() => {
  if (keys.size) sendLine({ keys: heldKeys() });
}, 150).unref();

export function killPlaySync(): void {
  if (child?.pid !== undefined && child.exitCode === null) {
    try { process.kill(-child.pid, "SIGKILL"); } catch { /* already gone */ }
  }
}
