import { mkdirSync, mkdtempSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { describe, expect, it } from "vitest";
import { CATALOG, listCheckpoints, listPolicies } from "./catalog.ts";
import { playCommand } from "./player.ts";

function fakeRuns(root: string, experiment: string, runs: Record<string, number[]>): void {
  for (const [run, iters] of Object.entries(runs)) {
    mkdirSync(join(root, experiment, run), { recursive: true });
    for (const i of iters) writeFileSync(join(root, experiment, run, `model_${i}.pt`), "");
  }
}

describe("catalog", () => {
  it("lists checkpoints newest run first, highest iteration first", () => {
    const root = mkdtempSync(join(tmpdir(), "duck-"));
    fakeRuns(root, "exp", { "2026-11-14_00-00-00_init": [0], "2026-11-15_06-11-39_x": [3000, 4997, 3500] });
    const cps = listCheckpoints(join(root, "exp"));
    expect(cps.map((c) => `${c.run}/${c.iteration}`)).toEqual([
      "2026-11-15_06-11-39_x/4997", "2026-11-15_06-11-39_x/3500", "2026-11-15_06-11-39_x/3000",
      "2026-11-14_00-00-00_init/0",
    ]);
  });

  it("prefers a pinned checkpoint and falls back to the newest", () => {
    const root = mkdtempSync(join(tmpdir(), "duck-"));
    fakeRuns(root, "xgoduck_oneleg_mf90_nofeedback", {
      "2026-11-15_06-11-39_mf90_nofeedback": [4997], "2026-11-15_07-45-27_mf90_nofeedback": [6496],
    });
    fakeRuns(root, "xgoduck_dance_mf90_nofeedback", { "2026-11-15_00-58-24_mf90_nofeedback": [2498] });
    const byId = Object.fromEntries(listPolicies(root).map((p) => [p.id, p]));
    expect(byId.oneleg.defaultCheckpoint).toMatch(/06-11-39_mf90_nofeedback\/model_4997\.pt$/);
    expect(byId.dance.defaultCheckpoint).toMatch(/model_2498\.pt$/);
    expect(byId.held.defaultCheckpoint).toBeUndefined();
  });

  it("has unique ids and builds the play command", () => {
    expect(new Set(CATALOG.map((c) => c.id)).size).toBe(CATALOG.length);
    expect(playCommand("Mjlab-X", "/a/model_1.pt", "cuda:1")).toEqual([
      "run", "play", "Mjlab-X", "--viewer", "viser", "--device", "cuda:1", "--checkpoint-file", "/a/model_1.pt",
    ]);
  });
});

import { parseLine, trainCommand } from "./trainer.ts";
import { parseGpus } from "./gpu.ts";

describe("trainer", () => {
  it("builds new and continue commands", () => {
    expect(trainCommand("Mjlab-X", { policyId: "x", iterations: 1500, envs: 3072, gpu: 0 })).toEqual([
      "run", "train", "Mjlab-X", "--env.scene.num-envs", "3072", "--agent.max-iterations", "1500", "--gpu-ids", "[0]",
    ]);
    const cont = trainCommand("Mjlab-X", {
      policyId: "x", iterations: 500, envs: 2048, gpu: 1, checkpoint: "/l/exp/2026-11-15_14-03-00_run/model_3997.pt",
    });
    expect(cont.slice(-6)).toEqual([
      "--agent.resume", "True", "--agent.load-run", "2026-11-15_14-03-00_run", "--agent.load-checkpoint", "model_3997.pt",
    ]);
  });

  it("parses rsl_rl progress lines", () => {
    const p = {};
    for (const line of [
      "[INFO] Logging experiment in directory: logs/rsl_rl/exp/2026-11-15_16-21-47_run",
      "                          Learning iteration 6496/7996                          ",
      "                            Mean reward: 1.64",
      "                    Mean episode length: 12.01",
      "                         Iteration time: 2.58s",
      "                                    ETA: 01:04:26",
    ]) parseLine(line, p);
    expect(p).toEqual({
      runDir: "logs/rsl_rl/exp/2026-11-15_16-21-47_run", iteration: 6496, total: 7996,
      meanReward: 1.64, episodeLength: 12.01, iterationTime: 2.58, eta: "01:04:26",
    });
  });

  it("maps nvidia-smi rows to CUDA order", () => {
    const gpus = parseGpus("0, NVIDIA GeForce RTX 5060 Ti, 363, 16311\n1, NVIDIA GeForce RTX 4080, 1867, 16376\n");
    expect(gpus.map((g) => [g.cuda, g.name])).toEqual([[0, "RTX 4080"], [1, "RTX 5060 Ti"]]);
  });
});
