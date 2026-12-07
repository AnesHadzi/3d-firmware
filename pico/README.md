> **Later.** Not started; the Pi 5 `scanner` program (see `../scanner/`) covers stage 1 without this board.

# firmware: motion and trigger controller (BTT SKR Pico, RP2040)

Not started. The plan:
- **Drives** the θ and φ steppers through the onboard TMC2209 drivers. Current and microstepping are set over UART, in StealthChop mode.
- **Generates the camera trigger** for both IMX296 boards and the **laser gate**, timed against the steps:
  - move;
  - settle;
  - N laser-on and laser-off frames.
- **Talks to the Pi 5 over USB serial** with a small line protocol:
  - `MOVE θ φ`
  - `SHOOT n exp_us`
  - `STATUS`
  - `STOP`
- **Language:** MicroPython or C (pico-sdk, PIO for steps and trigger). Klipper is the fallback if a ready-made motion stack is wanted.

First tasks once the board arrives:
1. Map the free pins from the BTT pinout PDF.
2. Spin one pancake motor.
3. Scope the trigger pulse.
