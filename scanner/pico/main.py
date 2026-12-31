# SKR Pico V1.0 turntable firmware (MicroPython). Line protocol over USB serial, one reply per command:
#   PING          -> OK scanner-pico <version>
#   STATUS        -> OK turn: drv=0x21 pos=<microsteps> en=0|1 [flags]; tilt: ...
#   MOVE <deg> [deg/s] -> OK <deg moved>  relative turn of the disc (default 90 deg/s); replies after the move ends
#   TILT <deg> <ratio> [deg/s] -> OK <deg moved> relative tilt through a ratio:1 gearbox (default 10 deg/s); no homing, no end limits yet
#   TILTED        -> OK <deg>           what the tilt has moved since the last TILTED (stopped moves included)
#   CURRENT <mA> [TILT] -> OK <mA>      run current of the turntable motor, or of the tilt motor, RMS
#   OFF           -> OK                 turntable released, the tilt keeps holding (quietly: StealthChop)
#   OFF TILT      -> OK                 tilt released
#   STOP          -> ends a running move (that command replies "ERR stopped")
# Turntable on the X driver, tilt on the Y driver. Pins: BTT SKR Pico V1.0 schematic.
import sys, select, time, math
from machine import Pin, UART

VERSION = "0.10"   # the Pi installs this file on the board when the version differs: raise it with every change

uart = UART(1, 115200, tx=Pin(8), rx=Pin(9), timeout=20)

MICROSTEPS = 16
HOLD_MA = 300                           # standing still: heat, all the time the tilt holds the arm
MAX_MA = 1000                           # motors are rated 1 A; the board could give more


class Axis:
    def __init__(self, step, dir, en, addr, steps_per_rev, max_sps, accel, run_ma, spread):
        self.step = Pin(step, Pin.OUT, value=0)
        self.dir = Pin(dir, Pin.OUT, value=0)
        self.en = Pin(en, Pin.OUT, value=1)     # active low: 1 = driver off
        self.addr = addr                        # driver UART address
        self.steps_per_rev = steps_per_rev      # of the output (disc or tilt)
        self.max_sps = max_sps                  # microsteps/s
        self.accel = accel                      # microsteps/s^2
        self.run_ma = run_ma                    # while moving, RMS
        self.spread = spread                    # SpreadCycle: full torque from the first step, but audible
        self.pos = 0


# direct drive, 90 deg/s
turn = Axis(11, 10, 12, 0, 200 * MICROSTEPS, 800, 1600, 600, False)
# geared, the ratio comes with each TILT: at most 1.5 motor rev/s
tilt = Axis(6, 5, 7, 2, 200 * MICROSTEPS, 4800, 9600, 900, True)   # the gears stick at the start
TILT_DEG_PER_S = 10
tilted_read = 0                        # tilt.pos at the last TILTED
START_SPS = 80

poller = select.poll()
poller.register(sys.stdin, select.POLLIN)
rx_line = ""


def crc8(data):
    crc = 0
    for byte in data:
        for _ in range(8):
            if (crc >> 7) ^ (byte & 1):
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
            byte >>= 1
    return crc


def send(frame):
    frame = bytes(frame) + bytes([crc8(frame)])
    uart.read()                         # drop old bytes
    uart.write(frame)
    uart.flush()
    time.sleep_ms(3)


def write_reg(axis, reg, val):
    send([0x05, axis.addr, reg | 0x80, (val >> 24) & 0xFF, (val >> 16) & 0xFF, (val >> 8) & 0xFF, val & 0xFF])


def read_reg(axis, reg):
    send([0x05, axis.addr, reg])
    time.sleep_ms(5)
    data = uart.read() or b""
    i = data.find(b"\x05\xff")          # reply header; our own echo comes first
    if i < 0 or len(data) < i + 8 or crc8(data[i:i + 7]) != data[i + 7]:
        raise OSError("no answer from the TMC2209 (is motor power on?)")
    return int.from_bytes(data[i + 3:i + 7], "big")


def current_bits(ma):
    # TMC2209 datasheet: I_rms = (CS+1)/32 * Vfs/(Rsense+20 mOhm) / sqrt(2); Rsense = 0.11, Vfs = 0.325 V (vsense=0)
    return max(0, min(31, round(ma / 1000 * 32 * math.sqrt(2) * 0.13 / 0.325) - 1))


def configure(axis):
    write_reg(axis, 0x00, 0x000001C4 if axis.spread else 0x000001C0)   # GCONF: UART controls, microsteps from register, SpreadCycle or StealthChop
    mres = 8 - int(math.log(MICROSTEPS, 2))
    write_reg(axis, 0x6C, (0x10010053 if axis.spread else 0x10000053) | (mres << 24))   # CHOPCONF: interpolate to 256, toff 3; SpreadCycle: blank time 2
    irun = current_bits(axis.run_ma)
    ihold = current_bits(min(HOLD_MA, axis.run_ma))
    write_reg(axis, 0x10, (8 << 16) | (irun << 8) | ihold)   # IHOLD_IRUN
    write_reg(axis, 0x11, 20)                 # TPOWERDOWN
    write_reg(axis, 0x70, 0xC10D0024)         # PWMCONF: datasheet default, autoscale


def stop_requested():
    global rx_line
    while poller.poll(0):
        c = sys.stdin.read(1)
        if c == "\n":
            line, rx_line = rx_line, ""
            if line.strip().upper() == "STOP":
                return True
        else:
            rx_line += c
    return False


def quiet(axis):
    # SpreadCycle hisses at standstill: hold with StealthChop. The next move's configure() goes back.
    if axis.spread:
        write_reg(axis, 0x00, 0x000001C0)


def move(axis, deg, speed=None):
    max_sps = axis.max_sps if speed is None else min(axis.max_sps, speed * axis.steps_per_rev / 360)
    steps = round(deg * axis.steps_per_rev / 360)
    configure(axis)                     # again each move: motor power may have been cycled
    read_reg(axis, 0x6F)                # fail loudly if the driver is not there
    axis.en.value(0)
    time.sleep_ms(100)                  # StealthChop measures at standstill
    axis.dir.value(1 if steps >= 0 else 0)
    n = abs(steps)
    sign = 1 if steps >= 0 else -1
    due = time.ticks_us()
    try:
        for i in range(n):
            ramp = min(i, n - 1 - i)        # trapezoid speed profile
            sps = min(max_sps, math.sqrt(START_SPS * START_SPS + 2 * axis.accel * ramp))
            due = time.ticks_add(due, int(1000000 / sps))
            while time.ticks_diff(due, time.ticks_us()) > 0:
                pass
            axis.step.value(1)
            axis.step.value(0)
            axis.pos += sign
            if i % 32 == 0 and stop_requested():
                raise OSError("stopped")
        time.sleep_ms(50)               # the arm comes to rest at full current
    finally:
        quiet(axis)
    return steps * 360 / axis.steps_per_rev


def status(name, axis):
    try:
        drv = read_reg(axis, 0x6F)
        version = read_reg(axis, 0x06) >> 24
    except OSError as e:
        return "%s: %s" % (name, e)
    flags = [n for bit, n in ((0, "OVERTEMP_WARN"), (1, "OVERTEMP"), (2, "SHORT_A"), (3, "SHORT_B")) if drv >> bit & 1]
    return " ".join(["%s: drv=0x%02x pos=%d en=%d" % (name, version, axis.pos, 1 - axis.en.value())] + flags)


def handle(line):
    global tilted_read
    parts = line.split()
    cmd = parts[0].upper()
    if cmd == "PING":
        return "scanner-pico " + VERSION
    if cmd == "STATUS":
        return "; ".join(status(n, a) for n, a in (("turn", turn), ("tilt", tilt)))
    if cmd in ("MOVE", "TILT"):
        axis, limit = (turn, 3600) if cmd == "MOVE" else (tilt, 90)
        deg = float(parts[1])
        if not -limit <= deg <= limit:
            raise ValueError("angle out of range")
        if cmd == "TILT":
            ratio = float(parts[2])
            if not 1 <= ratio <= 200:
                raise ValueError("ratio must be 1..200")
            tilt.steps_per_rev = 200 * MICROSTEPS * ratio
            speed = float(parts[3]) if len(parts) > 3 else TILT_DEG_PER_S
        else:
            speed = float(parts[2]) if len(parts) > 2 else None
        if speed is not None and not 1 <= speed <= 90:
            raise ValueError("speed must be 1..90 deg/s")
        return "%.3f" % move(axis, deg, speed)
    if cmd == "TILTED":
        steps, tilted_read = tilt.pos - tilted_read, tilt.pos
        return "%.3f" % (steps * 360 / tilt.steps_per_rev)
    if cmd == "CURRENT":
        ma = int(parts[1])
        if not 100 <= ma <= MAX_MA:
            raise ValueError("current must be 100..%d mA" % MAX_MA)
        axis = tilt if parts[2:] == ["TILT"] else turn
        axis.run_ma = ma
        configure(axis)
        quiet(axis)
        return str(ma)
    if cmd == "OFF":
        # plain OFF comes after every turn of the disc: the tilt must go on holding the arm
        (tilt if parts[1:] == ["TILT"] else turn).en.value(1)
        return ""
    if cmd == "STOP":
        return ""                       # nothing is moving
    raise ValueError("unknown command")


while True:
    c = sys.stdin.read(1)
    if c != "\n":
        rx_line += c
        continue
    line, rx_line = rx_line.strip(), ""
    if not line:
        continue
    try:
        print(("OK " + handle(line)).strip())
    except Exception as e:
        print("ERR", e)
