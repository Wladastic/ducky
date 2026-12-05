import { existsSync, readdirSync, statSync } from "node:fs";
import { join } from "node:path";
import type { Checkpoint, Policy } from "../shared/contracts.ts";
import { logRoot } from "./config.ts";

interface CatalogEntry {
  id: string;
  name: string;
  description: string;
  task: string;
  experiment: string;
  hint?: string;
  /** "run/model_N.pt" to start by default instead of the newest checkpoint. */
  preferred?: string;
  /** only runs whose name contains this (an experiment folder can hold teacher and student runs) */
  runFilter?: string;
}

const MF90 = "XgoDuck-MiuzeiMF90-M6-NoFeedback";

/** The MF90 build without joint feedback (what the real duck will run). Extend here. */
export const CATALOG: CatalogEntry[] = [
  {
    id: "standup", name: "Stand up", task: `Mjlab-StandUp-Flat-${MF90}`,
    experiment: "xgoduck_standup_miuzei_mf90_m6_nofeedback",
    description: "Gets up from any position: belly, back, sitting.",
  },
  {
    id: "walk", name: "Walk", task: `Mjlab-Velocity-Flat-${MF90}`,
    experiment: "xgoduck_velocity_miuzei_mf90_m6_nofeedback",
    description: "Walks by joystick.", hint: "Twist → Enable, then lin_vel_x / ang_vel_z.",
  },
  {
    id: "walk_turn", name: "Walk (turns, sidesteps, backwards)", task: `Mjlab-Velocity-Flat-XgoDuck-MiuzeiMF90-M6-Turn3-NoFeedback`,
    experiment: "xgoduck_velocity_mf90_turn_nofeedback", runFilter: "turn",
    description: "17.11.: walks straight, backwards, sideways, turns while walking and (slowly) on the spot.",
    hint: "Twist → Enable, then lin_vel_x / lin_vel_y / ang_vel_z.",
  },
  {
    id: "walk_groove", name: "Walk + groove (bobs to the beat)", task: `Mjlab-Velocity-Flat-XgoDuck-MiuzeiMF90-M6-Groove-NoFeedback`,
    experiment: "xgoduck_velocity_mf90_groove_nofeedback",
    description: "19.11.: the turning walk fine-tuned so head and body follow the Dance moves to a beat while it walks, turns or stands.",
    hint: "Twist → Enable to walk; the groove moves come in about 40 % of the head-command segments.",
  },
  {
    id: "standup_back_v2", name: "StandUp with the V2.7 back", task: `Mjlab-StandUp-Walls-XgoDuck-MiuzeiMF90-M6-BackV2-NoFeedback`,
    experiment: "xgoduck_standup_mf90_back_v2_nofeedback",
    description: "19.11.: StandUp beside walls with the deeper electronics case on the back (Ducky V2.7).",
    hint: "He starts lying; watch him get up next to walls and furniture.",
  },
  {
    id: "standup_props", name: "StandUp with objects", task: `Mjlab-StandUp-Props-XgoDuck-MiuzeiMF90-M6-Ducky-NoFeedback`,
    experiment: "xgoduck_standup_mf90_props_nofeedback",
    description: "22.11.: walls, corners, furniture, a step, a shoe and a bottle as movable objects; he also falls into them (leans on the wall, lands on the sofa) and starts from the situations saved in the full simulation. The Ducky as built (weighed, V2.10 case). Warm start: the V2.7 StandUp (model 3997).",
    hint: "Not trained yet: continue from the _init checkpoint in the Training tab.",
  },
  {
    id: "walk_rough", name: "Walk on uneven ground", task: `Mjlab-Velocity-Rough-${MF90}`,
    experiment: "xgoduck_velocity_rough_mf90_nofeedback",
    description: "Walks over steps and bumps up to 1.5 cm (carpet edges, mats). Training since 16.11.",
    hint: "Twist → Enable, then lin_vel_x / ang_vel_z.",
  },
  {
    id: "walk_household", name: "Walk in the flat", task: `Mjlab-Velocity-Household-${MF90}`,
    experiment: "xgoduck_velocity_household_mf90_nofeedback",
    description: "Walks over carpets, mats and sills up to 4 cm, cables, pens and small things. Training since 16.11.",
    hint: "Twist → Enable, then lin_vel_x / ang_vel_z.",
  },
  {
    id: "sneak", name: "Sneak", task: `Mjlab-Sneak-Flat-${MF90}`,
    experiment: "xgoduck_sneak_mf90_nofeedback",
    description: "Walks quietly, slowly and a little crouched.", hint: "Twist → Enable, then lin_vel_x / ang_vel_z.",
    // run 3 (stronger quiet costs) landed no softer and walked slower
    preferred: "2026-11-15_15-40-54_mf90_nofeedback/model_6496.pt",
  },
  {
    id: "sitstand", name: "Sit down / stand up", task: `Mjlab-SitStand-Flat-${MF90}`,
    experiment: "xgoduck_sitstand_miuzei_mf90_m6_nofeedback",
    description: "Sits down and gets up again.",
  },
  {
    id: "dance", name: "Dance", task: `Mjlab-Dance-Flat-${MF90}`,
    experiment: "xgoduck_dance_mf90_nofeedback",
    description: "Moves to a beat: bounce, sway, peck, look, groove.",
  },
  {
    id: "ballkick", name: "Ball kick", task: `Mjlab-BallKick-Flat-${MF90}`,
    experiment: "xgoduck_ball_kick_right_mf90_nofeedback",
    description: "Kicks the ball away with the right foot.",
  },
  {
    id: "oneleg", name: "One leg", task: `Mjlab-OneLeg-Flat-${MF90}`,
    experiment: "xgoduck_oneleg_mf90_nofeedback",
    description: "Lifts the left foot (right not learned yet).",
    hint: "Twist → Enable, lin_vel_y +1 = left foot up, 0 = both down.",
    preferred: "2026-11-15_06-11-39_mf90_nofeedback/model_4997.pt",
  },
  {
    id: "held", name: "Wiggle (held up)", task: `Mjlab-Held-Flat-${MF90}`,
    experiment: "xgoduck_held_mf90_nofeedback",
    description: "Hangs in the air and paddles with its legs.",
  },
  {
    id: "roulade", name: "Forward roll", task: `Mjlab-Roulade-Flat-${MF90}`,
    experiment: "xgoduck_roulade_mf90_nofeedback",
    description: "Forward roll from standing (not checked).",
  },
  {
    id: "rollers", name: "Roller skates", task: `Mjlab-Velocity-Swizzle-${MF90}`,
    experiment: "xgoduck_swizzle_mf90_nofeedback",
    description: "Skating: not learned, it only balances.", hint: "Twist → Enable, then lin_vel_x.",
  },
  {
    // with joint feedback: the teacher for a no-feedback student (the real duck has no feedback)
    id: "rollers_teacher", name: "Roller skates (teacher, feedback)", task: "Mjlab-Velocity-Swizzle-XgoDuck-MiuzeiMF90-M6",
    experiment: "xgoduck_swizzle_mf90_teacher",
    description: "Skating with joint feedback, training since 16.11.", hint: "Twist → Enable, then Push strength.",
  },
];

/** model_*.pt per run, newest first: run directories sort by their timestamp prefix (like play). */
export function listCheckpoints(experimentDir: string, runFilter?: string): Checkpoint[] {
  if (!existsSync(experimentDir)) return [];
  const out: Checkpoint[] = [];
  for (const run of readdirSync(experimentDir)) {
    if (runFilter && !run.includes(runFilter)) continue;
    const runDir = join(experimentDir, run);
    if (!statSync(runDir).isDirectory()) continue;
    for (const file of readdirSync(runDir)) {
      const m = /^model_(\d+)\.pt$/.exec(file);
      if (m) out.push({ run, file, iteration: Number(m[1]), path: join(runDir, file) });
    }
  }
  return out.sort((a, b) => (a.run === b.run ? b.iteration - a.iteration : a.run < b.run ? 1 : -1));
}

export function listPolicies(root = logRoot()): Policy[] {
  return CATALOG.map(({ preferred, runFilter, ...entry }) => {
    const checkpoints = listCheckpoints(join(root, entry.experiment), runFilter);
    const pick = checkpoints.find((c) => `${c.run}/${c.file}` === preferred) ?? checkpoints[0];
    return { ...entry, checkpoints, defaultCheckpoint: pick?.path };
  });
}
