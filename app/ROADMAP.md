# Roadmap

- [x] Policies in the simulator: start/stop, choose checkpoint, viewer in the window
- [x] Full simulation (Ducky): all MF90 policies in one duck, W A S D driving, buttons for sit/stand/dance/roll/kick/push/reset, gets up by himself after a fall (`sim/duck_sim.py`)
- [ ] Full simulation: head look with the arrow keys, sounds (quacks, songs) from the menu, sit-and-sing with head choreography
- [x] Real duck tab (Wi-Fi): live battery / IMU / walk state, walk on/off, W A S D Q E, sounds, head camera stream
- [ ] Real duck: more skills on the ESP (stand up, sit, dance), map from the real ToF
- [x] Calibration view: the duck hangs in the sim, one slider per servo (PCA9685 channel, angle, PWM µs), presets standing pose / servo centre (`sim/calib_sim.py`)
- [x] Real duck in the calibration tab: the same sliders over Wi-Fi (trunk firmware in ~/local_ai/ducky/firmware), all limp, save trims
- [ ] Trim +/− per joint in the tab (the firmware has /api/trim already)
- [ ] Idea (hardware): printed stop or button per servo, so one movement calibrates all servos by themselves
- [x] Start trainings from the menu and watch their progress
- [ ] Warm start from another policy (e.g. Dance from StandUp) and training variants (RightBias, Quieter)
- [ ] Export policies (ONNX) for the ESP32
- [ ] AppImage like llm-menu

## Behaviour ideas (11-15)
- [ ] Idle: StandUp as rest pose after every trick (kick → StandUp tested in sim: 100 % back to HOME)
- [ ] SitStand / Roulade: head turns oddly → reward for holding the head at HOME
- [ ] Camera: keep the head still in world orientation (gaze stabilisation) for sharp pictures
- [ ] ESP32 cam streams to the PC; detection of people / obstacles there (ToF in the face for close obstacles)
- [ ] Map of the surroundings, exploring
- [ ] Sees a person → walks over → ball kick / quacks / says something (sounds over I²S)

## Hardware later (11-15)
- [ ] Head board: ESP32-S3-CAM (OV3660) instead of ESP32-CAM, UART to the S3 DevKit
- [ ] Microphone: INMP441 (I²S) on the S3 DevKit
- [ ] Beak: it should move (not the fixed dummy); a metal-gear micro servo that fits the 1910 space is still to be found
- [ ] Display: 0.96" OLED SSD1306 I²C (0x3C) on the same I²C bus as PCA9685 / MPU-6050; no mount yet

## Later ideas (16.11.)
- [ ] Dock: walks there itself (ArUco marker on the dock, ToF for the last bit), magnetic pogo contacts, charger for 2S LiFePO4 in the dock; while docked: sleep, upload SD data from the head ESP, OTA updates, new policies as files
- [ ] Stumble reaction: IMU detects a stumble → stop, grumble, look down and search the spot, photo
- [ ] Apartment scan: scan rounds with slow head sweeps, video to the head SD card; when docked the PC builds a 3D model (SLAM / photogrammetry) → digital twin as a sim scene → explorer retrained overnight in his own apartment
- [ ] Own mischief: e.g. spots a carpet corner and tries to bite it (detection on the PC, GroundPick port + beak)
- [ ] Heading hold on the ESP with the gyro; next walk training with tighter tracking and heading envs
- [ ] Walk training on real carpet terrain: smaller patches, single edges 0.5–4 cm, mats up to 3 cm, soft and grippy ground
