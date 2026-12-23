import { createReadStream, existsSync, readFileSync, statSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
import fastifyStatic from "@fastify/static";
import Fastify, { type FastifyInstance } from "fastify";
import {
  calibJointSchema, calibMirrorSchema, calibPresetSchema, controlJobSchema, serialOpenSchema, serialSendSchema, duckCmdSchema, duckConsoleSchema, duckHostSchema, duckJointSchema, duckMoveSchema, duckTrimSchema, duckSoundSchema, duckVoiceSchema, fullSimRequestSchema, playRequestSchema, SIM_SLOTS, simActionSchema, simKeySchema,
  simPolicySchema, trainRequestSchema,
} from "../shared/contracts.ts";
import { listModels, MODEL_ID } from "./assembly.ts";
import { listPolicies } from "./catalog.ts";
import { config } from "./config.ts";
import { listGpus } from "./gpu.ts";
import { calibSend, getStatus, simAction, simKey, simPolicy, startCalibSim, startFullSim, startPlay, stopPlay } from "./player.ts";
import { closeSerial, controlState, openSerial, readSerial, sendSerial, startJob, stopJob } from "./control.ts";
import { listTrainings, runningOnGpu, startTraining, stopTraining } from "./trainer.ts";

const here = dirname(fileURLToPath(import.meta.url));

export async function startServer(): Promise<{ app: FastifyInstance }> {
  const app = Fastify({ logger: false });

  app.get("/api/policies", async () => listPolicies());
  app.get("/api/status", async () => getStatus());
  app.get("/api/project-status", async () => {
    const root = join(config.repoDir, "..");
    const local = join(root, "local", "STATUS.md");
    const file = existsSync(local) ? local : join(root, "STATUS.md");
    if (!existsSync(file)) return { text: "STATUS.md not found", mtime: 0 };
    return { text: readFileSync(file, "utf8"), mtime: statSync(file).mtimeMs };
  });

  app.get("/api/wiring", async () => {
    const file = join(config.hardwareDir, "wiring", "TEST_WIRING.md");
    if (!existsSync(file)) return { text: `${file} not found`, mtime: 0 };
    return { text: readFileSync(file, "utf8"), mtime: statSync(file).mtimeMs };
  });

  app.get("/api/wiring-plan", async (_req, reply) => {
    const file = join(config.hardwareDir, "wiring", "ducky_wiring.html");
    if (!existsSync(file)) return reply.code(404).send({ error: `${file} not found` });
    return reply.type("text/html; charset=utf-8").send(readFileSync(file, "utf8"));
  });

  app.post("/api/play", async (req, reply) => {
    const parsed = playRequestSchema.safeParse(req.body ?? {});
    if (!parsed.success) return reply.code(400).send({ error: parsed.error.message });
    const policy = listPolicies().find((p) => p.id === parsed.data.policyId);
    if (!policy) return reply.code(404).send({ error: `unknown policy ${parsed.data.policyId}` });
    const checkpoint = parsed.data.checkpoint ?? policy.defaultCheckpoint;
    if (checkpoint && !policy.checkpoints.some((c) => c.path === checkpoint)) {
      return reply.code(400).send({ error: "checkpoint does not belong to this policy" });
    }
    return startPlay(parsed.data, policy.task, checkpoint);
  });

  app.post("/api/fullsim", async (req, reply) => {
    const parsed = fullSimRequestSchema.safeParse(req.body ?? {});
    if (!parsed.success) return reply.code(400).send({ error: parsed.error.message });
    return startFullSim(parsed.data.device, parsed.data.world);
  });

  app.post("/api/sim/key", async (req, reply) => {
    const parsed = simKeySchema.safeParse(req.body ?? {});
    if (!parsed.success) return reply.code(400).send({ error: parsed.error.message });
    return simKey(parsed.data.key, parsed.data.down, parsed.data.shift) ? { ok: true } : reply.code(409).send({ error: "full simulation not running" });
  });
  app.post("/api/sim/action", async (req, reply) => {
    const parsed = simActionSchema.safeParse(req.body ?? {});
    if (!parsed.success) return reply.code(400).send({ error: parsed.error.message });
    return simAction(parsed.data.action) ? { ok: true } : reply.code(409).send({ error: "full simulation not running" });
  });

  app.post("/api/sim/policy", async (req, reply) => {
    const parsed = simPolicySchema.safeParse(req.body ?? {});
    if (!parsed.success) return reply.code(400).send({ error: parsed.error.message });
    const { slot, policyId, checkpoint } = parsed.data;
    if (!SIM_SLOTS[slot]?.policies.includes(policyId)) return reply.code(400).send({ error: `${policyId} does not fit ${slot}` });
    const policy = listPolicies().find((p) => p.id === policyId);
    if (!policy?.checkpoints.some((c) => c.path === checkpoint)) return reply.code(400).send({ error: "unknown checkpoint" });
    return simPolicy(slot, policy.task, checkpoint) ? { ok: true } : reply.code(409).send({ error: "full simulation not running" });
  });

  app.post("/api/calib/start", async (req, reply) => {
    const parsed = fullSimRequestSchema.pick({ device: true }).safeParse(req.body ?? {});
    if (!parsed.success) return reply.code(400).send({ error: parsed.error.message });
    return startCalibSim(parsed.data.device);
  });
  app.post("/api/calib/joint", async (req, reply) => {
    const parsed = calibJointSchema.safeParse(req.body ?? {});
    if (!parsed.success) return reply.code(400).send({ error: parsed.error.message });
    return calibSend({ joints: { [parsed.data.joint]: parsed.data.deg } }) ? { ok: true } : reply.code(409).send({ error: "calibration view not running" });
  });
  app.post("/api/calib/preset", async (req, reply) => {
    const parsed = calibPresetSchema.safeParse(req.body ?? {});
    if (!parsed.success) return reply.code(400).send({ error: parsed.error.message });
    return calibSend({ preset: parsed.data.preset }) ? { ok: true } : reply.code(409).send({ error: "calibration view not running" });
  });
  app.post("/api/calib/mirror", async (req, reply) => {
    const parsed = calibMirrorSchema.safeParse(req.body ?? {});
    if (!parsed.success) return reply.code(400).send({ error: parsed.error.message });
    return calibSend({ mirror: parsed.data }) ? { ok: true } : reply.code(409).send({ error: "calibration view not running" });
  });

  app.post("/api/stop", async () => {
    await stopPlay();
    return getStatus();
  });

  const duck = async (host: string, path: string) => {
    const res = await fetch(`http://${host}${path}`, { signal: AbortSignal.timeout(2000) });
    return res.json();
  };
  app.get<{ Querystring: { host?: string } }>("/api/duck/status", async (req, reply) => {
    const host = duckHostSchema.safeParse(req.query.host ?? "ducky.local");
    if (!host.success) return reply.code(400).send({ error: "bad host" });
    try { return await duck(host.data, "/api/status"); } catch (e) { return reply.code(502).send({ error: `duck not reachable: ${(e as Error).message}` }); }
  });
  app.get<{ Querystring: { host?: string; since?: string } }>("/api/duck/log", async (req, reply) => {
    const host = duckHostSchema.safeParse(req.query.host ?? "ducky.local");
    if (!host.success) return reply.code(400).send({ error: "bad host" });
    const since = Math.max(0, Math.floor(Number(req.query.since ?? 0)) || 0);
    try {
      const res = await fetch(`http://${host.data}/api/log?since=${since}`, { signal: AbortSignal.timeout(2000) });
      if (!res.ok) return reply.code(502).send({ error: `duck: HTTP ${res.status} (firmware without /api/log?)` });
      return { next: Number(res.headers.get("x-log-next") ?? since), text: await res.text() };
    } catch (e) { return reply.code(502).send({ error: `duck not reachable: ${(e as Error).message}` }); }
  });
  app.post("/api/duck/console", async (req, reply) => {
    const p = duckConsoleSchema.safeParse(req.body ?? {});
    if (!p.success) return reply.code(400).send({ error: p.error.message });
    try { return await duck(p.data.host, `/api/console?line=${encodeURIComponent(p.data.line)}`); }
    catch (e) { return reply.code(502).send({ error: `duck not reachable: ${(e as Error).message}` }); }
  });
  app.post("/api/duck/joint", async (req, reply) => {
    const p = duckJointSchema.safeParse(req.body ?? {});
    if (!p.success) return reply.code(400).send({ error: p.error.message });
    try { return await duck(p.data.host, `/api/joint?name=${encodeURIComponent(p.data.joint)}&deg=${p.data.deg}${p.data.speed ? `&speed=${p.data.speed}` : ""}`); }
    catch (e) { return reply.code(502).send({ error: `duck not reachable: ${(e as Error).message}` }); }
  });
  app.post("/api/duck/trim", async (req, reply) => {
    const p = duckTrimSchema.safeParse(req.body ?? {});
    if (!p.success) return reply.code(400).send({ error: p.error.message });
    try { return await duck(p.data.host, `/api/trim?name=${encodeURIComponent(p.data.joint)}&deg=${p.data.deg}`); }
    catch (e) { return reply.code(502).send({ error: `duck not reachable: ${(e as Error).message}` }); }
  });
  app.post("/api/duck/cmd", async (req, reply) => {
    const p = duckCmdSchema.safeParse(req.body ?? {});
    if (!p.success) return reply.code(400).send({ error: p.error.message });
    const path = {
      walk_on: "/api/walk?on=1", walk_off: "/api/walk?on=0", brain_on: "/api/brain?on=1", brain_off: "/api/brain?on=0",
      groove_on: "/api/groove?on=1", groove_off: "/api/groove?on=0",
    }[p.data.cmd as string] ?? `/api/${p.data.cmd}${p.data.cmd === "home" && p.data.speed ? `?speed=${p.data.speed}` : ""}`;
    try { return await duck(p.data.host, path); }
    catch (e) { return reply.code(502).send({ error: `duck not reachable: ${(e as Error).message}` }); }
  });
  app.post("/api/duck/move", async (req, reply) => {
    const p = duckMoveSchema.safeParse(req.body ?? {});
    if (!p.success) return reply.code(400).send({ error: p.error.message });
    try { return await duck(p.data.host, `/api/cmd?vx=${p.data.vx}&vy=${p.data.vy}&wz=${p.data.wz}`); }
    catch (e) { return reply.code(502).send({ error: `duck not reachable: ${(e as Error).message}` }); }
  });
  app.post("/api/duck/sound", async (req, reply) => {
    const p = duckSoundSchema.safeParse(req.body ?? {});
    if (!p.success) return reply.code(400).send({ error: p.error.message });
    try { return await duck(p.data.host, `/api/sound?name=${p.data.name}`); }
    catch (e) { return reply.code(502).send({ error: `duck not reachable: ${(e as Error).message}` }); }
  });

  app.post("/api/duck/voice", async (req, reply) => {
    const p = duckVoiceSchema.safeParse(req.body ?? {});
    if (!p.success || (!p.data.name && !p.data.say)) return reply.code(400).send({ error: p.success ? "name or say needed" : p.error.message });
    const q = p.data.say ? `say=${encodeURIComponent(p.data.say)}&mood=${p.data.mood ?? "neutral"}` : `name=${p.data.name}`;
    try { return await duck(p.data.host, `/api/voice?${q}`); }
    catch (e) { return reply.code(502).send({ error: `duck not reachable: ${(e as Error).message}` }); }
  });

  app.get("/api/control", async () => controlState());
  app.post("/api/control/job", async (req, reply) => {
    const p = controlJobSchema.safeParse(req.body ?? {});
    if (!p.success) return reply.code(400).send({ error: p.error.message });
    try { startJob(p.data.action, p.data.port, p.data.folder); return controlState(); }
    catch (e) { return reply.code(409).send({ error: (e as Error).message }); }
  });
  app.post("/api/control/stop", async () => { stopJob(); return controlState(); });
  app.post("/api/control/serial/open", async (req, reply) => {
    const p = serialOpenSchema.safeParse(req.body ?? {});
    if (!p.success) return reply.code(400).send({ error: p.error.message });
    openSerial(p.data.port);
    return controlState();
  });
  app.post("/api/control/serial/close", async () => { closeSerial(); return controlState(); });
  app.post("/api/control/serial/send", async (req, reply) => {
    const p = serialSendSchema.safeParse(req.body ?? {});
    if (!p.success) return reply.code(400).send({ error: p.error.message });
    try { sendSerial(p.data.line); return { ok: true }; } catch (e) { return reply.code(409).send({ error: (e as Error).message }); }
  });
  app.get<{ Querystring: { since?: string } }>("/api/control/serial", async (req) => readSerial(Number(req.query.since ?? 0) || 0));

  app.get("/api/gpus", async () => listGpus());
  app.get("/api/trainings", async () => listTrainings());

  app.post("/api/train", async (req, reply) => {
    const parsed = trainRequestSchema.safeParse(req.body ?? {});
    if (!parsed.success) return reply.code(400).send({ error: parsed.error.message });
    const policy = listPolicies().find((p) => p.id === parsed.data.policyId);
    if (!policy) return reply.code(404).send({ error: `unknown policy ${parsed.data.policyId}` });
    if (parsed.data.checkpoint && !policy.checkpoints.some((c) => c.path === parsed.data.checkpoint)) {
      return reply.code(400).send({ error: "checkpoint does not belong to this policy" });
    }
    const busy = runningOnGpu(parsed.data.gpu);
    if (busy) return reply.code(409).send({ error: `GPU ${parsed.data.gpu} is already training (${busy.policyId})` });
    return startTraining(parsed.data, policy.id, policy.task);
  });

  app.post<{ Params: { id: string } }>("/api/trainings/:id/stop", async (req) => {
    await stopTraining(req.params.id);
    return listTrainings();
  });

  app.get("/api/assembly/models", async () => listModels(config.assemblyDir));
  app.get<{ Params: { id: string } }>("/api/assembly/:id/parts", async (req, reply) => {
    const file = join(config.assemblyDir, `${req.params.id}.json`);
    if (!MODEL_ID.test(req.params.id) || !existsSync(file)) return reply.code(404).send({ error: `model ${req.params.id} not built` });
    return JSON.parse(readFileSync(file, "utf8"));
  });
  app.get<{ Params: { id: string } }>("/api/assembly/:id/glb", async (req, reply) => {
    const file = join(config.assemblyDir, `${req.params.id}.glb`);
    if (!MODEL_ID.test(req.params.id) || !existsSync(file)) return reply.code(404).send({ error: `model ${req.params.id} not built` });
    return reply.type("model/gltf-binary").send(createReadStream(file));
  });

  const clientDir = join(here, "..", "client");
  if (existsSync(clientDir)) await app.register(fastifyStatic, { root: clientDir });

  await app.listen({ host: config.host, port: config.port });
  return { app };
}
