import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";

const env = process.env;
const repo = join(dirname(fileURLToPath(import.meta.url)), "..", "..", "..");

export const config = {
  host: "127.0.0.1",
  port: Number(env.DUCK_MENU_PORT ?? 8893),
  rlDir: env.DUCK_MENU_RL_DIR ?? join(repo, "..", "xgoduck_rl"),
  dailyDir: env.DUCK_MENU_DAILY_DIR ?? join(repo, "local", "daily"),
  assemblyDir: env.DUCK_MENU_ASSEMBLY_DIR ?? join(repo, "hardware", "generators", "assembly"),
  hardwareDir: env.DUCK_MENU_HARDWARE_DIR ?? join(repo, "hardware"),
  repoDir: env.DUCK_MENU_REPO_DIR ?? join(repo, "app"),
  firmwareDir: env.DUCK_MENU_FIRMWARE_DIR ?? join(repo, "firmware"),
  viewerUrl: "http://localhost:8080",
};

export const logRoot = () => join(config.rlDir, "logs", "rsl_rl");
