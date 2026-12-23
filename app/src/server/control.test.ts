import { describe, expect, it } from "vitest";
import { controlJobSchema } from "../shared/contracts.ts";
import { lineSink } from "./control.ts";

describe("control", () => {
  it("folds esptool's carriage-return progress into one line", () => {
    const log: string[] = [];
    const sink = lineSink((line, replace) => { if (replace && log.length) log[log.length - 1] = line; else log.push(line); });
    sink(Buffer.from("Compiling\nWriting at 0x1000 (10 %)\rWriting at 0x2"));
    sink(Buffer.from("000 (50 %)\rWriting at 0x3000 (100 %)\nHash of data verified.\n"));
    expect(log).toEqual(["Compiling", "Writing at 0x3000 (100 %)", "Hash of data verified."]);
  });
  it("accepts only USB serial ports", () => {
    expect(controlJobSchema.safeParse({ action: "flash_head", port: "/dev/ttyACM0" }).success).toBe(true);
    expect(controlJobSchema.safeParse({ action: "flash_head", port: "/dev/sda" }).success).toBe(false);
    expect(controlJobSchema.safeParse({ action: "rm" }).success).toBe(false);
  });
});
