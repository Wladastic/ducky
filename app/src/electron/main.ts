import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
import { app, BrowserWindow, dialog, shell } from "electron";
import type { FastifyInstance } from "fastify";
import { startServer } from "../server/app.ts";
import { config } from "../server/config.ts";
import { killPlaySync, stopPlay } from "../server/player.ts";
import { killControlSync } from "../server/control.ts";
import { activeTrainingCount, killAllTrainingsSync, stopAllTrainings } from "../server/trainer.ts";

const here = dirname(fileURLToPath(import.meta.url));
const isDev = process.env.DUCK_MENU_DEV === "1";
// in dev Vite (8892) serves the client and proxies /api to `pnpm dev:server`
const appUrl = isDev ? "http://localhost:8892" : `http://${config.host}:${config.port}`;
let server: FastifyInstance | undefined;
let quitting = false;

async function waitFor(url: string, tries = 60): Promise<void> {
  for (let i = 0; i < tries; i++) {
    try {
      if ((await fetch(url)).ok) return;
    } catch { /* not up yet */ }
    await new Promise((r) => setTimeout(r, 500));
  }
}

async function createWindow(): Promise<void> {
  const win = new BrowserWindow({
    width: 1400, height: 900, minWidth: 1000, minHeight: 600,
    title: "Duck Menu", backgroundColor: "#14171c",
    icon: join(here, "..", "..", "build", "icon.png"),
    webPreferences: { contextIsolation: true, nodeIntegration: false },
  });
  // trainings are children of the menu: closing it would end them, so ask first
  win.on("close", (event) => {
    if (quitting || activeTrainingCount() === 0) return;
    const choice = dialog.showMessageBoxSync(win, {
      type: "warning", buttons: ["Cancel", "Stop trainings and quit"], defaultId: 0, cancelId: 0,
      message: `${activeTrainingCount()} training(s) still running.`,
      detail: "Quitting stops them. The last checkpoint is saved.",
    });
    if (choice === 0) event.preventDefault();
  });
  // The viewer is a cross-origin frame: key events there never reach the page, and viser flies its camera with
  // W A S D Q E. While the full simulation runs and the viewer has focus, the duck's keys go to the duck only.
  const simKeys = new Set(["w", "a", "s", "d", "q", "e", "shift"]);
  const apiBase = `http://${config.host}:${config.port}`;
  let fullSimRunning = false;
  const poll = setInterval(() => {
    fetch(`${apiBase}/api/status`).then((r) => r.json())
      .then((s: { policyId?: string; state?: string }) => { fullSimRunning = s.policyId === "fullsim" && s.state === "running"; })
      .catch(() => { fullSimRunning = false; });
  }, 1000);
  win.on("closed", () => clearInterval(poll));
  win.webContents.on("before-input-event", (event, input) => {
    const key = input.key === "Shift" ? "shift" : input.key.toLowerCase();
    if (!fullSimRunning || !simKeys.has(key) || (input.type !== "keyDown" && input.type !== "keyUp")) return;
    const focused = win.webContents.focusedFrame;
    if (!focused || focused === win.webContents.mainFrame) return; // the page sends its own keys (and keeps its inputs)
    event.preventDefault(); // not to viser's camera
    void fetch(`${apiBase}/api/sim/key`, {
      method: "POST", headers: { "content-type": "application/json" },
      body: JSON.stringify({ key, down: input.type === "keyDown", shift: key === "shift" ? undefined : input.shift }),
    }).catch(() => undefined);
  });
  win.webContents.setWindowOpenHandler(({ url }) => {
    void shell.openExternal(url);
    return { action: "deny" };
  });
  await waitFor(appUrl);
  await win.loadURL(appUrl);
}

app.whenReady().then(async () => {
  if (!isDev) server = (await startServer()).app;
  await createWindow();
});

app.on("window-all-closed", () => app.quit());
app.on("before-quit", (event) => {
  if (quitting) return;
  quitting = true;
  event.preventDefault();
  // the simulator must not outlive the menu
  Promise.all([stopPlay(), stopAllTrainings()]).finally(() => {
    killPlaySync();
    killAllTrainingsSync(); killControlSync();
    void server?.close();
    app.exit(0);
  });
});
