import { mkdtempSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { describe, expect, it } from "vitest";
import { listModels, MODEL_ID } from "./assembly.ts";

describe("assembly models", () => {
  it("lists models with both files, Ducky versions newest first, then known ids", () => {
    const dir = mkdtempSync(join(tmpdir(), "duck-asm-"));
    for (const id of ["zzz", "v2", "mf90", "microduck", "ducky_v2_7", "ducky_v2_10", "ducky_v2_0"]) {
      writeFileSync(join(dir, `${id}.json`), JSON.stringify({ title: `T ${id}`, colors: {}, parts: {} }));
      writeFileSync(join(dir, `${id}.glb`), "");
    }
    writeFileSync(join(dir, "v5.json"), "{}"); // no glb yet
    writeFileSync(join(dir, "broken.json"), "{");
    writeFileSync(join(dir, "broken.glb"), "");
    expect(listModels(dir)).toEqual([
      { id: "ducky_v2_10", title: "T ducky_v2_10" }, { id: "ducky_v2_7", title: "T ducky_v2_7" },
      { id: "ducky_v2_0", title: "T ducky_v2_0" }, { id: "mf90", title: "T mf90" }, { id: "v2", title: "T v2" },
      { id: "microduck", title: "T microduck" }, { id: "zzz", title: "T zzz" },
    ]);
  });

  it("rejects ids that could leave the folder", () => {
    for (const id of ["../x", "a/b", "A", "", "x.glb"]) expect(MODEL_ID.test(id)).toBe(false);
    expect(MODEL_ID.test("mf90")).toBe(true);
  });
});
