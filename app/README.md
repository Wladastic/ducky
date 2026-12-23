# Duck Menu

Desktop app for the XgoDuck (MF90 build, no joint feedback): start the trained policies in the simulator and watch them in the window. It also calibrates and drives the real duck over Wi-Fi.

```bash
pnpm install
pnpm app     # build and open the app
pnpm dev     # development: Vite 8892, API 8893, Electron
```

- Each policy runs `uv run play <task> --viewer viser` in `../xgoduck_rl` next to this repo (`DUCK_MENU_RL_DIR`). Only one runs at a time, because viser always uses port 8080.
- Stop or quitting the app ends the simulator. It runs in its own process group with its PID kept, so the kill reaches python too.
- **Training tab:** train new from scratch or continue from a checkpoint (iterations, environments, GPU).
  - One training per graphics card; progress, ETA and reward come from the rsl_rl log.
  - Logs go to `local/daily/<date>/duck-menu-trainings/`.
  - Trainings run as children of the app, with their process group and PID kept as the kill path. Closing the app asks first and stops them; the last checkpoint stays.
- **Parts 3D tab:** the MF90 duck, and next to it (checkboxes) the original V5 and V2 with their HD-1910s and the MicroDuck. Click a part to see its print file, count and what it replaces; hide whole categories or single parts (eye button, remembered), a slider pulls the models apart.
- **Control tab:** buttons for the `firmware` scripts (flash trunk / head over USB, trunk over Wi-Fi, upload a sound folder to the head) with their output, and a USB serial console (`arduino-cli monitor`) for the picked port. One job at a time; flashing closes the console on that port.
  - The models (`<model>.glb` + `<model>.json`) are built locally and are not part of this repo; `DUCK_MENU_ASSEMBLY_DIR` points to them.
- Policies and their training folders are listed in `src/server/catalog.ts`. Checkpoints are found automatically, newest run first; `preferred` pins a better one (OneLeg).

## Full simulation (Ducky)

"Ducky (full simulation)" at the top of the Simulation tab starts `sim/duck_sim.py` (run with the xgoduck_rl uv environment).
All MF90 no-feedback policies share one observation layout, action offsets and net size, so one duck
switches between them; the base is the full-collision StandUp model with the action freeze off and the walk solver settings
(`sim/policies.py`).

- Keys: W/S forward/back, A/D turn, Q/E sideways, Shift faster. The page and Electron (also while the viewer frame has focus)
  send key events to `/api/sim/key`; the server sends the held keys to python on stdin every 150 ms, python stops after 0.5 s of silence.
- Buttons: walk, sneak, sit down, stand up, dance, forward roll, kick, push, reset (`/api/sim/action`, also in the viser panel).
- After a fall (tilt > 40° or base lower than 105 mm for 0.5 s, not while sitting or rolling) the StandUp policy takes over until he is upright for 1 s.
- **Objects** (viser panel): wall, corner, sofa edge, cabinet, step, shoe, bottle, placed relative to where he faces
  (front/left/right/behind, gap to the object's face); the face sensor and his map see them. **Save as training start** writes
  his pose and the objects to `sim/standup_starts/`; the "StandUp with objects" training (xgoduck_rl `tasks/props.py`) starts
  15 % of its episodes from these. The full sim is now the Ducky as built: weighed masses and the V2.10 case.

