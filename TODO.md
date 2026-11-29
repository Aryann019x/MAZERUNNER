# TODO

## Done

- [x] Flash the motor-side fix and verify forward/reverse from the sensors
- [x] Add WiFi, live web diagnostics, independent wheel tests and OTA
- [x] Fix the left/right wheel side mapping (L fwd = physical left)
- [x] Add reset-reason and heap telemetry to the web page / `/health`

## Next

- [ ] Finish the trim/traction check on a fresh battery, in open floor
- [ ] Separate the ESP32 5V supply from the motor pack to stop brownouts on stall
- [ ] Run the maze after the trim is stable
- [ ] Test the neural page in a real maze (the simulator is only a guide)
- [ ] Log neural page decisions over serial for tuning
- [ ] Try a smaller laptop model or streaming ollama so the drive loop is faster than 2 s
- [ ] Run a longer CEM sweep and compare the result on the floor

## Hardware / future

- [ ] Add GM20-180SH encoders and closed-loop wheel speed; see
      `HARDWARE_GM20-180SH.md`
- [ ] Replace the assumed wheel speed in pose with encoder odometry
- [ ] Add a 5V buck / power switch / fuse carrier board per the hardware notes

## Work in progress

- The `ml/test_sim.py` and `ml/test_train_rl.py` checks are experimental and may
      fail while the policy and trainer are being reworked.
- The voice/laptop path needs Python packages, vosk and ollama; it is independent
      of the drive tests.
