import { existsSync, readdirSync, readFileSync } from "node:fs";
import { join } from "node:path";
import type { AssemblyModel } from "../shared/contracts.ts";

/** Model ids are file stems in the assembly folder; nothing else may reach the file system. */
export const MODEL_ID = /^[a-z0-9_-]{1,40}$/;
const ORDER = ["mf90", "v5", "v2", "microduck"];

/** Every <id>.json with a matching <id>.glb, built by assembly_glb.py / sim_glb.py. */
export function listModels(dir: string): AssemblyModel[] {
  if (!existsSync(dir)) return [];
  const models: AssemblyModel[] = [];
  for (const file of readdirSync(dir)) {
    const id = file.replace(/\.json$/, "");
    if (!file.endsWith(".json") || !MODEL_ID.test(id) || !existsSync(join(dir, `${id}.glb`))) continue;
    try {
      const title = JSON.parse(readFileSync(join(dir, file), "utf8")).title;
      models.push({ id, title: typeof title === "string" ? title : id });
    } catch {
      // half-written or broken json: leave the model out until it is rebuilt
    }
  }
  // Ducky print-set versions first, newest on top (the first model is shown by default), then the others
  const ducky = (id: string) => /^ducky_v(\d+)_(\d+)$/.exec(id);
  const version = (id: string) => { const m = ducky(id); return m ? Number(m[1]) * 1000 + Number(m[2]) : -1; };
  const rank = (id: string) => (ducky(id) ? -1 : ORDER.includes(id) ? ORDER.indexOf(id) : ORDER.length);
  return models.sort((a, b) => rank(a.id) - rank(b.id) || version(b.id) - version(a.id) || a.id.localeCompare(b.id));
}
