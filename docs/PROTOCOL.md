# PN Racing programmable servo protocol

Decoded from logic analyzer captures of the **PN Racing USB programmer (#500804U)**
and the **PN-V2105** PC software, talking to a PN servo board **500804C V4** (ID
`500833`, firmware V031201). The captures are in [`../captures`](../captures).

## 1. Electrical: the part that matters most

**This is what made or broke every attempt.** Read it before building anything.

| | Measured |
|---|---|
| Servo's own pull-up on the signal wire | ~21 kΩ to ~3 V (the line floats up to ~3 V when nobody drives it) |
| Servo's reply driver | weak: ~950 Ω when it pulls low |
| A master's low level (RP2040 bench, ELRS receiver) | 0.2–0.35 V |

- The programmer is **open-drain**. It **pulls the line low** for a 0 and **releases
  it** for a 1, and the servo's own pull-up makes the high.
- The servo answers by pulling the same wire low through its **weak ~950 Ω driver**.
- So whatever is on the wire must **not hold the line high with less than a few kΩ**,
  or the servo's low never gets low enough to read:

| What the servo sees | Servo's reply low | Readable by a 3.3 V chip? |
|---|---|---|
| open-drain master, nothing else (PN programmer, RP2040 bench) | ~0.1–0.2 V | ✅ |
| 10 kΩ pull-up to 3.3 V | ~0.3 V | ✅ (tested) |
| push-pull TX through 1 kΩ (USB-TTL adapter) | ~1.6 V | ❌ |
| ~500 Ω pull-up (ER3C-i receiver outputs) | 2.1–2.35 V | ❌ |

- The **servo hears** a push-pull or strongly pulled-up master fine, because its
  input threshold is normal. Only **reading** fails. That's why a receiver with
  strong pull-ups can still *write* settings.
- If the signal wire floats (programmer unplugged or unpowered) while the servo has
  power, the servo may twitch or pulse. Keep the line held low, or connected to the
  programmer.

## 2. Timing (what the PN programmer does)

```
servo power on ─┐
line held LOW   │ ~1.4 s
                └─ 5 ms HIGH ─ request ─ servo reply ─ LOW ≥20 ms ─ 5 ms HIGH ─ request … every ~300 ms
```

- **9600 baud, 8 data bits, no parity, 2 stop bits.** The programmer sends 11 bit
  times per byte.
- Between requests the line is held **low**. Each request starts with the line
  **high for 5 ms**. That's longer than any PWM pulse, so the servo can tell it apart
  from a normal signal.
- The servo answers right after the request, while the line is released.
- The first request comes ~1.4 s after power-up. Later requests come about every 300 ms.
- The servo also answered when the line was high for 180 ms at boot, and when the
  programmer's initial power blip was left out. Neither one is required.

## 3. Frames (Dynamixel 1.0 style)

```
request  FF FF  ID  LEN  INSTR  params…  CHK
reply    FF FF  ID  LEN  00     data…    CHK
```

- `ID` = `01`.
- `LEN` = number of params + 2.
- `CHK` = `~(ID + LEN + INSTR + params…) & 0xFF`, that is, the inverted sum of every
  byte after `FF FF`.
- A reply has status `00` where the instruction was.

### Instructions

| Instr | Params | Reply | What |
|---|---|---|---|
| `8A` | `00 04` | `03 03 12 01` | Version / "are you there". The programmer's poll. |
| `CD` | `addr n` | n bytes | Read memory |
| `CB` | `addr data…` | **none** | Write memory |
| `5A` | `00 01` | `AA` | Factory reset |

Example frames:

```
poll                FF FF 01 04 8A 00 04 6C
  reply             FF FF 01 06 00 03 03 12 01 DF     (firmware V031201)
read settings       FF FF 01 04 CD 00 3B F2           (59 bytes from 0x00)
read name/date      FF FF 01 04 CD 3B 24 CE           (36 bytes from 0x3B)
factory reset       FF FF 01 04 5A 00 01 9F
write settings      FF FF 01 3E CB 00 <59 bytes> CHK
write name/date     FF FF 01 27 CB 3B <36 bytes> CHK
```

**Writing** (what PN-V2105 does when you click *Write*):
1. Write the 59-byte settings block at `0x00`.
2. Wait **125 ms**.
3. Write the 36-byte name/date block at `0x3B`.
4. Read back to check (the PN software reads the block again).

## 4. Memory map

`0x00–0x3A`: settings (59 bytes). `0x3B–0x5E`: name/ID and date (36 bytes).

| Offset | Setting | Encoding |
|---|---|---|
| 0–3 | Calibration for the input mode | Normal `3B D0 0B F6`, Futaba SR `19 1F 0A C4`, Sanwa SSR `0B 3E 03 1C` |
| 4, 5 | Servo angle | degrees (both bytes the same) |
| 6 | Neutral | raw − 128 (−128…127) |
| 11 | Damping | 0–255, copied to 40, 42, 44 |
| 12 | Sensitivity | `10` ultra high, `20` high, `30` medium, `40` low |
| 15 | Power (low) | power raw − 20 |
| 17, 18, 19 | PWM power | % × 255 / 100 (rounded up) |
| 37 | Flags | see below |
| 48, 49, 50 | Programming date | day, month, year − 2000 |
| 53–58 | Overload protection, 3 levels | per level: max output (% × 2.55), time (× 0.102 s) |

**Flags (byte 37)**

| Bits | Meaning |
|---|---|
| `0x03` | direction: `01` normal, `02` inverted |
| `0x04` | Sanwa SSR input |
| `0x08` | Futaba SR (narrow band) input |
| `0x10` | soft start |
| `0x60` | signal lost: `00` release, `40` keep position, `60` go to neutral |
| `0x80` | overload protection on |

**Example: a full settings block** (500833 servo, Futaba SR mode, angle 90,
neutral −67, damping 120):

```
19 1F 0A C4 5A 5A 3D 03 00 26 00 78 20 00 00 EB 05 FF FF FF 18 10 0C 08 02 00 26 00 26 00
26 00 00 00 00 01 01 E9 40 00 78 00 78 00 78 00 00 00 18 08 17 00 00 A0 32 80 50 40 78
```

**Name/date block** (as written by PN-V2105):

```
23 E3 00 00 00 35 30 30 38 33 33 2A 2A 00 … 00 01      ("500833**")
```

Bytes not listed in the map were never seen to change. Read your own servo first and
keep its values. Don't copy someone else's block into your servo.

The settings encoding is implemented in C++ in `PnServoProtocol.h` (`getSetting` /
`setSetting`), inside the [elrs-pn-servo](https://github.com/tegots123/elrs-pn-servo) fork
(`src/lib/PnServo/`).
