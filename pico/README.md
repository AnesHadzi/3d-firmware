# firmware/pico: motor control on the BTT SKR Pico V1.0 (RP2040)

[`../scanner/pico/main.py`](../scanner/pico/main.py) (MicroPython) drives the turntable and tilt motors on command over USB serial. It ships in the app update, and the Pi installs it on the board when its `VERSION` differs: raise `VERSION` with every change.
The camera trigger and the laser stay on the Pi (GPIO18, GPIO23), as the `scanner` program expects; moving them to
this board is a later step. The Pi turns the disc with `scanner move` and `scanner scan`.

Pins are from BTT's `Hardware/BTT SKR Pico V1.0-PIN.pdf` and `-SCH.pdf` (github.com/bigtreetech/SKR-Pico).

## 1. Flash MicroPython (on the Mac, nothing else connected)

1. Download the **Raspberry Pi Pico** (RP2040, not Pico W / Pico 2) `.uf2` from <https://micropython.org/download/RPI_PICO/>.
2. Fit the **BOOT** jumper and the **VUSB** jumper (VUSB powers the board from USB).
3. Connect a USB-C **data** cable to the Mac and press **RESET**. A drive `RPI-RP2` appears.
4. Copy the `.uf2` onto it. The drive disappears.
5. Unplug, **remove the BOOT jumper**.

## 2. Copy the firmware (bring-up without a Pi)

From `firmware/scanner/pico/`:

    python3 -m venv ~/.venvs/mp && ~/.venvs/mp/bin/pip install mpremote
    ~/.venvs/mp/bin/mpremote cp main.py :main.py + reset

`main.py` then starts on every power-up. To replace it later, run the same command; `mpremote` interrupts the
running program with Ctrl-C.

## 3. Wiring (everything unplugged while wiring)

| From | To | Notes |
|---|---|---|
| Turntable motor cable | SKR Pico **X** motor socket | See "coil check" below |
| Tilt motor cable | SKR Pico **Y** motor socket | Same coil check |
| 12 V (or 24 V) supply, 2 A, + and − | **POWER** screw terminal (`12/24V`, `GND`) | Check the polarity with a multimeter first |
| SKR Pico USB-C | A Pi 5 USB port (Mac for bring-up) | Data only once motor power is on |

- **Remove the VUSB jumper** when the 12 V supply powers the board; leave it fitted only for USB-only work.
- Do **not** feed the Pi from the board: the Pi keeps its own 27 W supply.
- Do **not** plug the scanner's laser into the `Laser` socket: it carries the motor power input voltage. The laser stays
  where it is, on the Pi.
- Never plug or unplug a motor while motor power is on; that can destroy the driver.

**Coil check** (motor unplugged from the board, multimeter on ohms): in the plug, **pins 1+2 are one coil and
pins 3+4 the other**. Each pair reads a few ohms; across the pairs reads open. This is the usual order, so a stock
motor cable normally fits as it is. BTT's silkscreen `2B 1B 1A 2A` is misleading (read it as B2 B1 A1 A2): see
<https://github.com/bigtreetech/SKR-Pico/issues/6>. If the cable does not match, move the pins in the plug.

## 4. First spin

Disc off or free to turn, motor power on, USB connected:

    ~/.venvs/mp/bin/mpremote connect auto repl     # exit with Ctrl-]

Type (the echo is not shown, press Enter after each):

| Command | Expected |
|---|---|
| `PING` | `OK scanner-pico 0.7` |
| `STATUS` | `OK turn: drv=0x21 pos=0 en=0; tilt: drv=0x21 pos=0 en=0` |
| `MOVE 10` | disc turns 10°, `OK 10.012` |
| `MOVE -10` | back |
| `MOVE 30 10` | same, at 10°/s (default 90) |
| `MOVE 360` | one smooth turn in about 4.5 s |
| `TILT 2 16` | tilts 2° through the 16:1 gearbox, `OK 2.000` |
| `OFF` | turntable released, tilt keeps holding |
| `OFF TILT` | tilt released |

`TILT` has no homing and no end limits yet: start with small angles and watch the arm. `STOP` ends a running move. `CURRENT 700` raises the run current (start: 600 mA, holding: half of it, limit 800).

| Symptom | Cause |
|---|---|
| `ERR no answer from the TMC2209` | motor power off: the drivers are powered from it, not from USB |
| Motor buzzes or jitters, does not turn | Coil pairs mixed: do the coil check |
| Skips steps or stalls | `CURRENT 700`; check the disc runs freely on its bearings |
| Turns the wrong way | Swap the two levels in `axis.dir.value(...)` in `main.py`, or swap the two wires of one coil in the plug |

## Next
1. Tilt in `scanner scan`, with StallGuard homing.
2. Optionally camera trigger and laser gate from this board.
