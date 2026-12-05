import { z } from "zod";

export const checkpointSchema = z.object({
  run: z.string(),
  file: z.string(),
  iteration: z.number(),
  path: z.string(),
});
export type Checkpoint = z.infer<typeof checkpointSchema>;

export const policySchema = z.object({
  id: z.string(),
  name: z.string(),
  description: z.string(),
  task: z.string(),
  experiment: z.string(),
  hint: z.string().optional(),
  checkpoints: z.array(checkpointSchema),
  /** Path of the checkpoint started when none is picked. */
  defaultCheckpoint: z.string().optional(),
});
export type Policy = z.infer<typeof policySchema>;

export const playRequestSchema = z.object({
  policyId: z.string(),
  checkpoint: z.string().optional(),
  device: z.string().default("cuda:1"),
});
export type PlayRequest = z.infer<typeof playRequestSchema>;

/** The full simulation: all policies in one duck, keys + buttons (sim/duck_sim.py). */
export const FULL_SIM_ID = "fullsim";
export const SIM_WORLDS = ["flat", "apartment"] as const;
export type SimWorld = (typeof SIM_WORLDS)[number];
export const fullSimRequestSchema = z.object({ device: z.string().default("cuda:1"), world: z.enum(SIM_WORLDS).default("flat") });
export const SIM_ACTIONS = ["walk", "sneak", "sit", "stand", "dance", "roll", "kick", "push", "reset", "look", "stopnav", "clearmap"] as const;
export type SimAction = (typeof SIM_ACTIONS)[number];
/** Skills of the full simulation and the catalog policies that can fill them (same obs, same net). */
export const SIM_SLOTS: Record<string, { label: string; policies: string[] }> = {
  walk: { label: "Walk", policies: ["walk", "walk_turn", "walk_rough", "walk_household"] },
  sneak: { label: "Sneak", policies: ["sneak"] },
  sitstand: { label: "Sit / stand", policies: ["sitstand"] },
  standup: { label: "Get up", policies: ["standup"] },
  dance: { label: "Dance", policies: ["dance"] },
  roulade: { label: "Forward roll", policies: ["roulade"] },
  ballkick: { label: "Kick", policies: ["ballkick"] },
};
export const simPolicySchema = z.object({ slot: z.string(), policyId: z.string(), checkpoint: z.string() });

/** Keys the duck listens to; everything else stays with the page. */
export const SIM_KEYS = ["w", "a", "s", "d", "q", "e", "shift"] as const;
export const simKeySchema = z.object({ key: z.enum(SIM_KEYS), down: z.boolean(), shift: z.boolean().optional() });
export const simActionSchema = z.object({ action: z.enum(SIM_ACTIONS) });

/** Calibration view (sim/calib_sim.py): the duck hangs in the air, one slider per servo. Angles in degrees,
 * 0 = servo centre (1500 us), like `a CH DEG` of the servo test firmware. Channels are the planned PCA9685 wiring. */
export const CALIB_ID = "calib";
export interface CalibJoint {
  channel: number;
  joint: string;
  label: string;
  min: number;
  max: number;
  /** angle in the standing pose (HOME) */
  home: number;
  /** false: no joint in the simulation (the beak) */
  sim: boolean;
}
export const CALIB_JOINTS: CalibJoint[] = [
  { channel: 0, joint: "neck_pitch", label: "Neck pitch", min: -90, max: 60, home: 20, sim: true },
  { channel: 1, joint: "head_pitch", label: "Head pitch", min: -90, max: 90, home: 20, sim: true },
  { channel: 2, joint: "head_yaw", label: "Head yaw", min: -90, max: 90, home: 0, sim: true },
  { channel: 3, joint: "head_roll", label: "Head roll", min: -25, max: 25, home: 0, sim: true },
  { channel: 4, joint: "beak", label: "Beak", min: -45, max: 45, home: 0, sim: false },
  { channel: 5, joint: "left_hip_yaw", label: "Left hip yaw", min: -12.6, max: 25.8, home: 0, sim: true },
  { channel: 6, joint: "left_hip_roll", label: "Left hip roll", min: -22, max: 22, home: -5, sim: true },
  { channel: 7, joint: "left_hip_pitch", label: "Left hip pitch", min: -90, max: 90, home: -22, sim: true },
  { channel: 8, joint: "left_knee", label: "Left knee", min: -90, max: 90, home: -0.3, sim: true },
  { channel: 9, joint: "left_ankle", label: "Left ankle", min: -75, max: 75, home: 22, sim: true },
  { channel: 10, joint: "right_hip_yaw", label: "Right hip yaw", min: -25.8, max: 12.6, home: 0, sim: true },
  { channel: 11, joint: "right_hip_roll", label: "Right hip roll", min: -22, max: 22, home: 5, sim: true },
  { channel: 12, joint: "right_hip_pitch", label: "Right hip pitch", min: -90, max: 90, home: 22, sim: true },
  { channel: 13, joint: "right_knee", label: "Right knee", min: -90, max: 90, home: 0.3, sim: true },
  { channel: 14, joint: "right_ankle", label: "Right ankle", min: -75, max: 75, home: -22, sim: true },
];
/** PWM pulse for an angle, as in the servo test firmware */
export const pulseUs = (deg: number) => Math.round(1500 + deg * 11.1);
export const calibJointSchema = z.object({
  joint: z.enum(CALIB_JOINTS.map((j) => j.joint) as [string, ...string[]]),
  deg: z.number().min(-90).max(90),
});
export const calibPresetSchema = z.object({ preset: z.enum(["home", "centre"]) });

export type PlayState = "idle" | "starting" | "running" | "stopping" | "exited";

export interface PlayStatus {
  state: PlayState;
  policyId?: string;
  checkpoint?: string;
  startedAt?: number;
  exitCode?: number | null;
  viewerUrl: string;
  log: string[];
}

export const trainRequestSchema = z.object({
  policyId: z.string(),
  /** Continue from this checkpoint (same experiment); omitted = train from scratch. */
  checkpoint: z.string().optional(),
  iterations: z.number().int().min(1).max(50_000),
  envs: z.number().int().min(64).max(8192).default(3072),
  /** CUDA index as mjlab sees it: 0 = RTX 4080, 1 = RTX 5060 Ti. */
  gpu: z.number().int().min(0).max(1),
});
export type TrainRequest = z.infer<typeof trainRequestSchema>;

export interface TrainProgress {
  iteration?: number;
  total?: number;
  meanReward?: number;
  episodeLength?: number;
  iterationTime?: number;
  eta?: string;
  runDir?: string;
}

export interface Training {
  id: string;
  policyId: string;
  task: string;
  gpu: number;
  iterations: number;
  envs: number;
  checkpoint?: string;
  logPath: string;
  startedAt: number;
  state: "running" | "stopping" | "done" | "failed" | "stopped";
  exitCode?: number | null;
  progress: TrainProgress;
  log: string[];
}

export interface GpuInfo {
  cuda: number;
  name: string;
  usedMiB: number;
  totalMiB: number;
}

export interface AssemblyPart {
  label: string;
  category: string;
  /** Print file relative to xgoduck_hardware/structure, or null (bought / not printed). */
  file: string | null;
  count: number;
  original?: string;
  joint?: string;
  fit_mm?: number;
  /** Where the pose comes from when it was not fitted onto the sim (3MF assembly, estimate). */
  source?: string;
}

export interface AssemblyModel {
  id: string;
  title: string;
}

export interface AssemblyInfo {
  title?: string;
  colors: Record<string, number[]>;
  parts: Record<string, AssemblyPart>;
}

/** The real duck (trunk ESP32-S3 firmware, ~/local_ai/ducky/firmware) over Wi-Fi. */
export const duckHostSchema = z.string().regex(/^[A-Za-z0-9.-]{1,64}$/, "host name or IP");
export const duckConsoleSchema = z.object({ host: duckHostSchema, line: z.string().min(1).max(200) });
export const duckJointSchema = z.object({ host: duckHostSchema, joint: z.string().max(40), deg: z.number().min(-90).max(90) });
export const DUCK_CMDS = ["home", "off", "save", "walk_on", "walk_off", "brain_on", "brain_off", "standup", "groove_on", "groove_off"] as const;
export const duckCmdSchema = z.object({ host: duckHostSchema, cmd: z.enum(DUCK_CMDS) });
export const duckMoveSchema = z.object({ host: duckHostSchema, vx: z.number().min(-0.15).max(0.35), vy: z.number().min(-0.2).max(0.2), wz: z.number().min(-1.5).max(1.5) });
export const duckSoundSchema = z.object({ host: duckHostSchema, name: z.string().regex(/^[a-z0-9_]{1,40}$/) });
export const VOICE_NAMES = ["happy", "curious", "sad", "sleepy", "annoyed", "startled", "proud", "ouch", "play", "greet", "chirp", "coo",
  "peck", "inquire", "alarm", "wheee", "sing", "snore"] as const;
export const VOICE_MOODS = ["neutral", "question", "happy", "sad", "angry", "excited"] as const;
export const duckVoiceSchema = z.object({
  host: duckHostSchema,
  name: z.enum(VOICE_NAMES).optional(),
  say: z.string().max(60).regex(/^[\p{L} ,.!?-]*$/u).optional(),
  mood: z.enum(VOICE_MOODS).optional(),
});
export interface DuckStatus {
  battery_v: number;
  pca: boolean;
  imu: boolean;
  gravity: number[];
  wifi: { mode: string; ip: string; rssi: number };
  joints: { name: string; channel: number; active: boolean; deg: number; trim: number; dir?: number }[];
  sounds: string[];
  gravity_trunk?: number[];
  tof?: Record<string, number | null>;
  walk?: { on: boolean; standing_up?: boolean; pending: boolean; ms: number; cmd: number[]; stopped: string };
  head?: { seen_ms_ago: number; last: string };
  brain?: { mode: string; energy: number; joy: number; bored: number[]; trick: number; pet_cmd: number[] };
  music?: { on: boolean; bpm: number; confidence: number };
  camera?: Record<string, { bearing: number; size: number; conf: number } | null>;
}

/** Control tab: runs the firmware scripts (one job at a time) and a USB serial console. */
export const usbPortSchema = z.string().regex(/^\/dev\/tty(ACM|USB)\d{1,3}$/, "USB serial port");
export const CONTROL_ACTIONS = ["flash_trunk", "flash_head", "trunk_wifi", "sounds"] as const;
export type ControlAction = (typeof CONTROL_ACTIONS)[number];
export const controlJobSchema = z.object({
  action: z.enum(CONTROL_ACTIONS),
  port: usbPortSchema.optional(),
  folder: z.string().min(1).max(400).optional(),
});
export const serialOpenSchema = z.object({ port: usbPortSchema });
export const serialSendSchema = z.object({ line: z.string().min(1).max(200) });
export interface UsbPort { path: string; name: string }
export interface ControlJob {
  id: string;
  action: ControlAction;
  port?: string;
  state: "running" | "done" | "failed" | "stopped";
  exitCode?: number | null;
  startedAt: number;
  log: string[];
}
export interface ControlState {
  ports: UsbPort[];
  job?: ControlJob;
  serial?: { port: string; open: boolean };
}
