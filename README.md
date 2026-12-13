# PN Racing Servo Programmer (DIY)

How the **PN Racing USB servo programmer** talks to a PN programmable servo board,
and how to build your own programmer with a **€4 RP2040 board and a resistor**.

> Not affiliated with or endorsed by PN Racing. Everything here comes from
> observing the signal wire. Use at your own risk.

To program the servo **from your radio** through an ExpressLRS receiver, see
**[elrs-pn-servo](https://github.com/tegots123/elrs-pn-servo)**.

## How it works in one minute

- The servo is programmed **over its signal wire**: 9600 baud, 8N2, Dynamixel-1.0
  style frames `FF FF 01 len instr params ~sum`.
- The programmer keeps the line **low**, raises it for **5 ms** before each request,
  and polls every ~300 ms, starting ~1.4 s after the servo is powered.
- Commands: `8A` version/poll, `CD` read, `CB` write (no reply), `5A` factory reset.
  All settings sit in a **59-byte block** at address 0. Name and date sit in a
  36-byte block at 0x3B.
- **The key discovery:** the programmer must be **open-drain** (pull low, release
  for high). The servo answers through a weak ~950 Ω driver against its own ~21 kΩ
  pull-up. Anything that holds the line high harder (a normal UART TX through
  1 kΩ, or a receiver output with a ~500 Ω pull-up) makes the reply unreadable.
  The servo still *hears* such a master, but you can't hear the servo.

Details: **[docs/PROTOCOL.md](docs/PROTOCOL.md)**. What we tried and why things
failed: **[docs/LESSONS.md](docs/LESSONS.md)**.

## What's in this repo

| Path | What |
|---|---|
| `rp2040/pn_rp2040/pn_rp2040.ino` | **Working DIY programmer / test bench** for a Waveshare RP2040-Zero (or Pico). Open-drain, PN timing, reads the servo, built-in scope. |
| `tools/serlog.py` | Talk to the RP2040 from PowerShell and save everything to a file |
| `tools/pnprobe.py` | Early experiment with a USB-TTL adapter (CH340). Did **not** get replies. Kept for reference. |
| `captures/` | PulseView captures of the PN programmer + PN-V2105 for every setting (20–45) |
| `captures/failed_attempts/` | Captures of the CH340 attempts |

## Build the RP2040 programmer

### You need
- Waveshare **RP2040-Zero** (or a Raspberry Pi Pico)
- One resistor, **470 Ω–1 kΩ** (680 Ω used)
- Servo power: the car (receiver power pins) or any 5–7.4 V supply
- Optional: two 1 kΩ resistors for power sense (**5 V servo supply only**)

### Wiring

```
GP0 ──┐
      ├──[680 Ω]──── servo signal (white/yellow)
GP1 ──┘
GND ──────────────── servo − (black)  and supply −
servo + (red) ────── car / 5–7.4 V supply   (NOT the RP2040)
```

Optional, only when the servo runs from **5 V**:

```
servo + ──[1k]──┬──[1k]── GND
                └──────── GP2      (power sense for the "auto" command)
```

Never put 6–7.4 V on GP2. RP2040 pins aren't 5 V tolerant either. The 2:1 divider
is only safe with a 5 V supply.

**Nothing else** may be connected to the servo signal while programming: no
receiver, no USB-TTL adapter, no logic analyzer probe with a pull-up.

### Flash
1. Arduino IDE → Boards Manager → install **Raspberry Pi Pico/RP2040** (Earle
   Philhower).
2. Board: **Waveshare RP2040 Zero**. Hold **BOOT** while plugging in USB the first time
   (it shows up as a UF2 drive), then click **Upload**.
3. Close the Arduino Serial Monitor and use `serlog.py` instead. It lets you copy
   the whole output and saves it to a file:

   ```powershell
   py -m pip install pyserial
   py tools\serlog.py COM16 servo.txt
   ```

### Use
With the servo **unpowered**:

```
go          count down 3-2-1-GO -> power the servo exactly at GO
```

Within a couple of seconds you should see:

```
>>> SERVO ANSWERED: firmware V031201 <<<
```

Then type:

```
read        reads the 59-byte settings block and the name/ID block
stop        stop polling (line stays low)
status      current options
```

Other useful commands:
- `auto` (needs the GP2 divider): waits for servo power by itself.
- `poll`: start polling when the servo is already on.
- `scope power|boot|frame`: records the signal voltage on GP26 through 1 kΩ
  (≤3.3 V only) and prints it as a table.
- `drive od|pp` and `listen high|hiz`: let you reproduce the failure modes
  described in LESSONS.md.

> The sketch currently **reads**. Writing is the same frame with instruction `CB`
> (see PROTOCOL.md §3). It's implemented and tested in the ELRS receiver fork
> (`src/lib/PnServo/`), and can be ported to this sketch: build the 59-byte block,
> send `CB 00 …`, wait 125 ms, send `CB 3B …`, then read back.

## Building your own (any microcontroller, or Python)

1. **Open-drain output.** Drive low for 0. For 1, switch the pin to **input** (no
   pull-up). On an RP2040, call `gpio_disable_pulls()`: the pads have ~50 kΩ
   pull-downs by default, which spoil the high.
2. **Listen on the same wire** with the pin as an input, no pull-up or pull-down, and
   nothing else holding the line.
3. **Timing:** line low; for each request, 5 ms high → frame (9600 8N2) → listen
   ~20 ms → low again; repeat every 300 ms. First request ~1.4 s after servo power.
4. Frames and checksum: PROTOCOL.md §3. Settings map: §4.

**Python on a PC:** a USB-TTL adapter's TX is push-pull. Through 1 kΩ the servo's
reply only reaches ~1.6 V, which the adapter reads as high, so this failed in our
tests. In theory a **4.7 kΩ** series resistor brings the reply down to ~0.5 V and
could work (untested). The reliable way is the RP2040 above, driven from Python
through its USB serial port (`serlog.py`).

**ESP8266/ESP32:** the open-drain method works on an ESP8266/ESP8285: the
ELRS fork does exactly this (`PnServoWire.cpp`). A bare D1 Mini pin has no strong
pull-up, so it should read too. That's untested as a standalone board.

## Licence

GPL-3.0 (see `LICENSE`).
