import { homedir } from "node:os";
import { join } from "node:path";

const env = process.env;

export const config = {
  host: "127.0.0.1",
  port: Number(env.DUCK_MENU_PORT ?? 8893),
  /** The mjlab training repo; `uv run play` runs here. */
  rlDir: env.DUCK_MENU_RL_DIR ?? join(homedir(), "local_ai", "xgoduck_rl"),
  /** Training logs go to <dailyDir>/<date>/duck-menu-trainings/. */
  dailyDir: env.DUCK_MENU_DAILY_DIR ?? join(homedir(), "local_ai", "daily"),
  /** assembly_glb.py / sim_glb.py output: <model>.glb + <model>.json. */
  assemblyDir: env.DUCK_MENU_ASSEMBLY_DIR ?? join(homedir(), "local_ai", "ducky", "hardware", "generators", "assembly"),
  /** Print sets and wiring docs (wiring/TEST_WIRING.md shows in the Wiring tab). */
  hardwareDir: env.DUCK_MENU_HARDWARE_DIR ?? join(homedir(), "local_ai", "ducky", "hardware"),
  /** This repository (the full simulation script is in sim/). */
  repoDir: env.DUCK_MENU_REPO_DIR ?? join(homedir(), "local_ai", "ducky", "app"),
  /** firmware: the Control tab runs its scripts (flash-trunk.sh, flash-head.sh, …). */
  firmwareDir: env.DUCK_MENU_FIRMWARE_DIR ?? join(homedir(), "local_ai", "ducky", "firmware"),
  /** viser serves the simulator view here (mjlab default). */
  viewerUrl: "http://localhost:8080",
};

export const logRoot = () => join(config.rlDir, "logs", "rsl_rl");
