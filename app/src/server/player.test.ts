import { describe, expect, it } from "vitest";
import { calibSend, calibSimCommand, fullSimCommand, heldKeys, simKey } from "./player.ts";

describe("full simulation", () => {
  it("runs this repo's sim script with the RL repo's uv environment", () => {
    expect(fullSimCommand("cuda:1", "/r/duck-menu")).toEqual(["run", "python", "/r/duck-menu/sim/duck_sim.py", "--device", "cuda:1", "--world", "flat"]);
    expect(fullSimCommand("cuda:1", "/r/duck-menu", "apartment").slice(-2)).toEqual(["--world", "apartment"]);
  });

  it("tracks held keys and drops stale ones (missed key-up)", () => {
    expect(simKey("w", true)).toBe(false); // nothing running: not delivered, but remembered
    simKey("shift", true);
    expect(heldKeys()).toMatchObject({ w: true, shift: true, a: false });
    simKey("w", false);
    expect(heldKeys().w).toBe(false);
    simKey("shift", false);
    expect(heldKeys().shift).toBe(false);
  });

  it("keeps shift while held (modifiers do not repeat) and follows the shift flag of other keys", () => {
    simKey("shift", true);
    expect(heldKeys(Date.now() + 5000).shift).toBe(true);
    simKey("w", true, false); // W pressed without shift: shift was let go
    expect(heldKeys()).toMatchObject({ w: true, shift: false });
    simKey("w", true, true);
    expect(heldKeys().shift).toBe(true);
    simKey("w", false, false);
  });
});

describe("calibration view", () => {
  it("runs the calibration script and only sends while it runs", () => {
    expect(calibSimCommand("cuda:1", "/r/duck-menu")).toEqual(["run", "python", "/r/duck-menu/sim/calib_sim.py", "--device", "cuda:1"]);
    expect(calibSend({ preset: "home" })).toBe(false);
  });
});
