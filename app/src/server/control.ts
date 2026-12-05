import { spawn, type ChildProcess } from "node:child_process";
import { existsSync, readdirSync, readlinkSync } from "node:fs";
import { join, resolve } from "node:path";
import type { ControlAction, ControlJob, ControlState, UsbPort } from "../shared/contracts.ts";
import { config } from "./config.ts";

/** Control tab: the firmware scripts as jobs (one at a time) and one USB serial console (arduino-cli monitor). */

const SCRIPT: Record<ControlAction, string> = {
  flash_trunk: "flash-trunk.sh",
  flash_head: "flash-head.sh",
  trunk_wifi: "flash-trunk-wifi.sh",
  sounds: "upload-sounds.sh",
};
const MAX_LOG = 400;

let job: ControlJob | undefined;
let jobProc: ChildProcess | undefined;

let serial: { port: string; proc: ChildProcess; open: boolean } | undefined;
let serialText = "";
let serialBase = 0;  // characters dropped from the front of serialText

/** USB serial ports with their /dev/serial/by-id name (says which chip/board it is). */
export function listPorts(): UsbPort[] {
  const names = new Map<string, string>();
  const byId = "/dev/serial/by-id";
  if (existsSync(byId)) {
    for (const n of readdirSync(byId)) {
      try { names.set(resolve(byId, readlinkSync(join(byId, n))), n.replace(/^usb-/, "").replace(/-if\d+$/, "")); } catch { /* gone */ }
    }
  }
  return readdirSync("/dev").filter((n) => /^tty(ACM|USB)\d+$/.test(n)).sort()
    .map((n) => ({ path: `/dev/${n}`, name: names.get(`/dev/${n}`) ?? "" }));
}

export function controlState(): ControlState {
  return {
    ports: listPorts(),
    job: job && { ...job, log: job.log.slice(-200) },
    serial: serial && { port: serial.port, open: serial.open },
  };
}

/** Split output on newlines and carriage returns (esptool's "Writing at … (n %)" rewrites one line). */
export function lineSink(push: (line: string, replace: boolean) => void) {
  let partial = "";
  let lastWasCr = false;
  return (d: Buffer) => {
    const text = partial + d.toString().replace(/\x1b\[[0-9;]*[A-Za-z]/g, "");
    const parts = text.split(/(\r\n|\n|\r)/);
    partial = parts.pop() ?? "";
    for (let i = 0; i < parts.length; i += 2) {
      const line = parts[i], sep = parts[i + 1];
      if (line.trim()) push(line, lastWasCr);
      lastWasCr = sep === "\r";
    }
  };
}

export function startJob(action: ControlAction, port?: string, folder?: string): ControlJob {
  if (job?.state === "running") throw new Error(`still running: ${job.action}`);
  if ((action === "flash_trunk" || action === "flash_head") && !port) throw new Error("pick a USB port");
  if (action === "sounds" && (!folder || !existsSync(folder))) throw new Error(`folder not found: ${folder ?? ""}`);
  // flashing needs the port free
  if (port && serial?.port === port) closeSerial();
  const args = action === "sounds" ? [folder!] : port ? [port] : [];
  const script = SCRIPT[action];
  const j: ControlJob = { id: Date.now().toString(36), action, port, state: "running", startedAt: Date.now(), log: [`$ ./${script} ${args.join(" ")}`] };
  job = j;
  const proc = spawn("bash", [join(config.firmwareDir, script), ...args], {
    cwd: config.firmwareDir, detached: true, stdio: ["ignore", "pipe", "pipe"],
  });
  jobProc = proc;
  const sink = lineSink((line, replace) => {
    if (replace && j.log.length) j.log[j.log.length - 1] = line; else j.log.push(line);
    if (j.log.length > MAX_LOG) j.log.splice(0, j.log.length - MAX_LOG);
  });
  proc.stdout?.on("data", sink);
  proc.stderr?.on("data", sink);
  proc.on("error", (e) => j.log.push(`error: ${e.message}`));
  proc.on("exit", (code) => {
    if (jobProc === proc) jobProc = undefined;
    j.exitCode = code;
    if (j.state === "running") j.state = code === 0 ? "done" : "failed";
    j.log.push(j.state === "done" ? "— done —" : j.state === "stopped" ? "— stopped —" : `— failed (exit ${code}) —`);
  });
  return j;
}

export function stopJob(): void {
  if (!jobProc?.pid || job?.state !== "running") return;
  job.state = "stopped";
  try { process.kill(-jobProc.pid, "SIGTERM"); } catch { /* gone */ }
}

export function openSerial(port: string): void {
  closeSerial();
  const proc = spawn("arduino-cli", ["monitor", "--quiet", "-p", port, "-c", "baudrate=115200"], {
    detached: true, stdio: ["pipe", "pipe", "pipe"],
  });
  const s = { port, proc, open: true };
  serial = s;
  const add = (t: string) => {
    serialText += t;
    if (serialText.length > 200_000) { const cut = serialText.length - 150_000; serialText = serialText.slice(cut); serialBase += cut; }
  };
  add(`\n[${port} open]\n`);
  proc.stdout?.on("data", (d: Buffer) => add(d.toString()));
  proc.stderr?.on("data", (d: Buffer) => add(d.toString()));
  proc.on("error", (e) => add(`\n[error: ${e.message}]\n`));
  proc.on("exit", () => { s.open = false; add(`\n[${port} closed]\n`); });
}

export function closeSerial(): void {
  if (!serial) return;
  const { proc } = serial;
  serial.open = false;
  if (proc.pid && proc.exitCode === null) try { process.kill(-proc.pid, "SIGTERM"); } catch { /* gone */ }
}

export function sendSerial(line: string): void {
  if (!serial?.open) throw new Error("serial console not open");
  serial.proc.stdin?.write(`${line}\n`);
}

/** Text since position `since` (same counting as the trunk's /api/log). */
export function readSerial(since: number): { next: number; text: string } {
  const end = serialBase + serialText.length;
  const from = Math.max(since, serialBase);
  return { next: end, text: since > end ? serialText : serialText.slice(from - serialBase) };
}

export function killControlSync(): void {
  for (const p of [jobProc, serial?.proc]) if (p?.pid && p.exitCode === null) try { process.kill(-p.pid, "SIGKILL"); } catch { /* gone */ }
}
