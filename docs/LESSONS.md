# What failed, and why

The PN protocol itself was decoded in an afternoon. Getting a DIY device to hear the
servo took far longer. These are the dead ends, so you don't repeat them.

## 1. USB-TTL adapter (CH340) + 1 kΩ: the servo never answered

- **Wiring:** TXD → 1 kΩ → signal, RXD on the signal. This is the same wiring that works
  for Hobbywing ESCs.
- **Tried:** many baud rates and stop bits, holding the line low (BREAK) at boot,
  powering the servo at the right moment, a diode instead of the resistor, 5 V and 3.3 V
  jumper settings. Captures 46–52 are in `captures/failed_attempts/`.
- **Why it failed:** the adapter's TX drives the line *high* through 1 kΩ between bytes.
  The servo's weak (~950 Ω) reply then only pulls the line down to ~1.6 V, which is
  above the adapter's "low" threshold. The servo was probably answering all along.

## 2. RP2040, first attempts: also "no answer"

There were three separate mistakes:
1. **GP0 (TX) and GP1 (RX) joined *before* the resistor, with TX still driving high
   while listening.** GP1 saw TX's own high, not the servo. Fix: release TX while
   listening (`listen hiz`) or use open-drain.
2. **RP2040 pad pull-downs** (~50 kΩ, on by default). They pulled the released line
   toward 0 V. Fix: `gpio_disable_pulls()`.
3. **One resistor leg not making contact** on the breadboard. Measure your joints.

After fixing all three and switching to **open-drain** (`drive od`), the servo
answered on the first try. It answered on PN-programmer power and on car power,
with the line held high for 180 ms at boot, and with a 10 kΩ pull-up added.

## 3. Things that turned out *not* to matter
- The PN programmer's short power blip at plug-in (on 0.03 ms, off 19 ms).
- The line being high (instead of low) for the first 180 ms after power-up, as it is
  when a receiver boots.

## 4. Things that cause servo twitching
- The signal wire floating while the servo has power. For example, the RP2040 lost
  USB, or the signal cable was unplugged first. **Unplug servo power first.**
- Connecting the scope input (GP26) while the board isn't powered.

## 5. Receiver outputs with pull-ups
The RadioMaster ER3C-i has ~500 Ω pull-ups to 3.3 V on its servo outputs (measured:
OUT1 540 Ω, OUT2 380 Ω). It can *write* to the servo but can't hear it. The servo's
low only reaches 2.1–2.35 V there. Details and the workaround are in the
**elrs-pn-servo** repo.

## Rule of thumb
Before connecting any programmer, measure **between 3.3 V and the signal pin** with an
ohmmeter (programmer unpowered):
- open, or ≥ ~10 kΩ: it can read the servo;
- a few hundred Ω: it can only write.
