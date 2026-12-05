import { execFile } from "node:child_process";
import { promisify } from "node:util";
import type { GpuInfo } from "../shared/contracts.ts";

const run = promisify(execFile);

/** nvidia-smi numbers the cards by PCI bus, CUDA (and mjlab's --gpu-ids) puts the fastest first.
 * On this box: CUDA 0 = RTX 4080, CUDA 1 = RTX 5060 Ti. */
export const CUDA_ORDER = ["4080", "5060"];

export function parseGpus(csv: string): GpuInfo[] {
  const out: GpuInfo[] = [];
  for (const line of csv.trim().split("\n")) {
    const [, name, used, total] = line.split(",").map((s) => s.trim());
    if (!name) continue;
    const cuda = CUDA_ORDER.findIndex((tag) => name.includes(tag));
    if (cuda < 0) continue;
    out.push({ cuda, name: name.replace("NVIDIA GeForce ", ""), usedMiB: parseInt(used, 10), totalMiB: parseInt(total, 10) });
  }
  return out.sort((a, b) => a.cuda - b.cuda);
}

export async function listGpus(): Promise<GpuInfo[]> {
  try {
    const { stdout } = await run("nvidia-smi", ["--query-gpu=index,name,memory.used,memory.total", "--format=csv,noheader,nounits"]);
    return parseGpus(stdout);
  } catch {
    return [];
  }
}
