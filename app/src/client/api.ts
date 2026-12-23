import type { ControlAction, ControlState, DuckStatus, GpuInfo, PlayRequest, PlayStatus, Policy, SimAction, SimWorld, TrainRequest, Training } from "../shared/contracts.ts";

async function call<T>(path: string, init?: RequestInit): Promise<T> {
  const res = await fetch(path, {
    ...init,
    headers: init?.body ? { "content-type": "application/json" } : undefined,
  });
  const body = await res.json();
  if (!res.ok) throw new Error(body?.error ?? res.statusText);
  return body as T;
}

export const api = {
  policies: () => call<Policy[]>("/api/policies"),
  status: () => call<PlayStatus>("/api/status"),
  wiring: () => call<{ text: string; mtime: number }>("/api/wiring"),
  projectStatus: () => call<{ text: string; mtime: number }>("/api/project-status"),
  play: (req: Partial<PlayRequest> & { policyId: string }) =>
    call<PlayStatus>("/api/play", { method: "POST", body: JSON.stringify(req) }),
  stop: () => call<PlayStatus>("/api/stop", { method: "POST", body: "{}" }),
  fullSim: (world: SimWorld = "flat", device = "cuda:1") =>
    call<PlayStatus>("/api/fullsim", { method: "POST", body: JSON.stringify({ device, world }) }),
  simKey: (key: string, down: boolean, shift?: boolean) =>
    call<{ ok: true }>("/api/sim/key", { method: "POST", body: JSON.stringify({ key, down, shift }) }),
  simPolicy: (slot: string, policyId: string, checkpoint: string) =>
    call<{ ok: true }>("/api/sim/policy", { method: "POST", body: JSON.stringify({ slot, policyId, checkpoint }) }),
  calibStart: (device = "cuda:1") => call<PlayStatus>("/api/calib/start", { method: "POST", body: JSON.stringify({ device }) }),
  calibJoint: (joint: string, deg: number) => call<{ ok: true }>("/api/calib/joint", { method: "POST", body: JSON.stringify({ joint, deg }) }),
  calibPreset: (preset: "home" | "centre") => call<{ ok: true }>("/api/calib/preset", { method: "POST", body: JSON.stringify({ preset }) }),
  calibMirror: (gravity: number[], joints: Record<string, number>, tof?: number | null) =>
    call<{ ok: true }>("/api/calib/mirror", { method: "POST", body: JSON.stringify({ gravity, joints, tof }) }),
  simAction: (action: SimAction) => call<{ ok: true }>("/api/sim/action", { method: "POST", body: JSON.stringify({ action }) }),
  duckStatus: (host: string) => call<DuckStatus>(`/api/duck/status?host=${encodeURIComponent(host)}`),
  duckLog: (host: string, since: number) => call<{ next: number; text: string }>(`/api/duck/log?host=${encodeURIComponent(host)}&since=${since}`),
  duckConsole: (host: string, line: string) => call<{ ok: true }>("/api/duck/console", { method: "POST", body: JSON.stringify({ host, line }) }),
  duckJoint: (host: string, joint: string, deg: number, speed?: number) =>
    call<{ ok: true }>("/api/duck/joint", { method: "POST", body: JSON.stringify({ host, joint, deg, speed }) }),
  duckCmd: (host: string, cmd: "home" | "off" | "save" | "walk_on" | "walk_off" | "brain_on" | "brain_off" | "standup" | "groove_on" | "groove_off" | "imu_level", speed?: number) =>
    call<{ ok: true }>("/api/duck/cmd", { method: "POST", body: JSON.stringify({ host, cmd, speed }) }),
  duckTrim: (host: string, joint: string, deg: number) =>
    call<{ ok: true }>("/api/duck/trim", { method: "POST", body: JSON.stringify({ host, joint, deg }) }),
  duckMove: (host: string, vx: number, vy: number, wz: number) =>
    call<{ ok: true }>("/api/duck/move", { method: "POST", body: JSON.stringify({ host, vx, vy, wz }) }),
  duckSound: (host: string, name: string) => call<{ ok: true }>("/api/duck/sound", { method: "POST", body: JSON.stringify({ host, name }) }),
  duckVoice: (host: string, v: { name?: string; say?: string; mood?: string }) =>
    call<{ ok: true }>("/api/duck/voice", { method: "POST", body: JSON.stringify({ host, ...v }) }),
  control: () => call<ControlState>("/api/control"),
  controlJob: (action: ControlAction, port?: string, folder?: string) =>
    call<ControlState>("/api/control/job", { method: "POST", body: JSON.stringify({ action, port, folder }) }),
  controlStop: () => call<ControlState>("/api/control/stop", { method: "POST", body: "{}" }),
  serialOpen: (port: string) => call<ControlState>("/api/control/serial/open", { method: "POST", body: JSON.stringify({ port }) }),
  serialClose: () => call<ControlState>("/api/control/serial/close", { method: "POST", body: "{}" }),
  serialSend: (line: string) => call<{ ok: true }>("/api/control/serial/send", { method: "POST", body: JSON.stringify({ line }) }),
  serialRead: (since: number) => call<{ next: number; text: string }>(`/api/control/serial?since=${since}`),
  gpus: () => call<GpuInfo[]>("/api/gpus"),
  trainings: () => call<Training[]>("/api/trainings"),
  train: (req: TrainRequest) => call<Training>("/api/train", { method: "POST", body: JSON.stringify(req) }),
  stopTraining: (id: string) => call<Training[]>(`/api/trainings/${id}/stop`, { method: "POST", body: "{}" }),
};
