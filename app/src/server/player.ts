import { spawn, type ChildProcess } from "node:child_process";
import { join } from "node:path";
import { CALIB_ID, FULL_SIM_ID, SIM_KEYS, type PlayRequest, type PlayStatus, type SimAction, type SimWorld } from "../shared/contracts.ts";
import { config } from "./config.ts";

const MAX_LOG = 400;
let child: ChildProcess | undefined;
let status: PlayStatus = { state: "idle", viewerUrl: config.viewerUrl, log: [] };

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
  try { process.kill(-proc.pid, "SIGINT"); } catch {}
  const timer = setTimeout(() => {
    try { process.kill(-proc.pid!, "SIGKILL"); } catch {}
  }, 5_000);
  await exited;
  clearTimeout(timer);
}

function launch(args: string[], policyId: string, checkpoint: string | undefined, withStdin: boolean): PlayStatus {
  status = { state: "starting", policyId, checkpoint, startedAt: Date.now(), viewerUrl: config.viewerUrl, log: [] };
  push(`$ uv ${args.join(" ")}`);
  const proc = spawn("uv", args, { cwd: config.rlDir, detached: true, stdio: [withStdin ? "pipe" : "ignore", "pipe", "pipe"] });
  child = proc;
  proc.stdin?.on("error", () => undefined);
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

export function calibSend(
  obj: { joints: Record<string, number> } | { preset: "home" | "centre" } | { mirror: { gravity: number[]; joints: Record<string, number>; tof?: number | null } },
): boolean {
  const stdin = child?.stdin;
  if (status.policyId !== CALIB_ID || !stdin || stdin.destroyed) return false;
  stdin.write(`${JSON.stringify(obj)}\n`);
  return true;
}

const keys = new Map<string, number>();
const KEY_STALE_MS = 1500;

function sendLine(obj: unknown): boolean {
  const stdin = child?.stdin;
  if (status.policyId !== FULL_SIM_ID || !stdin || stdin.destroyed) return false;
  stdin.write(`${JSON.stringify(obj)}\n`);
  return true;
}

export function heldKeys(now = Date.now()): Record<string, boolean> {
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
    try { process.kill(-child.pid, "SIGKILL"); } catch {}
  }
}
