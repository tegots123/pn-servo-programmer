#!/usr/bin/env python3
"""
pnprobe.py - check whether a PN Racing servo answers on its signal wire.

Sends the same poll as the PN USB programmer every 0.3 s:
  line low >= 20 ms, high 5 ms, then  FF FF 01 04 8A 00 04 6C  at 9600 8N1
and prints any reply. A reply looks like:  FF FF 01 06 00 03 03 12 01 DF

Wiring (CH340, jumper on 3.3V; on 5V the board's RX LED stops the 1 kOhm path working):
  CH340 TXD --[1 kOhm]--+-- servo signal (white/yellow)
  CH340 RXD ------------+
  CH340 GND ------------- servo / car ground
  Servo + and - from the car (receiver power pins), NOT from the CH340.
  For --dtr also:  CH340 DTR --|<|-- servo signal   (1N4004, stripe towards DTR)

Usage:
  py pnprobe.py COM4            poll forever (Ctrl+C to stop)
  py pnprobe.py COM4 --once     one poll
  py pnprobe.py COM4 --fast     poll every ~50 ms (to catch the power-up window)
  py pnprobe.py COM4 --fast --hold-high
                                keep the line HIGH between polls (servo sees a high
                                signal wire when it powers up, like with the PN programmer)
"""
import argparse
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("pyserial is missing: py -m pip install pyserial")

POLL = bytes([0xFF, 0xFF, 0x01, 0x04, 0x8A, 0x00, 0x04, 0x6C])


def checksum_ok(f):
    return len(f) >= 6 and ((~sum(f[2:-1])) & 0xFF) == f[-1]


def find_reply(data):
    """Return the first valid status frame (FF FF 01 len 00 ...) in data."""
    for i in range(len(data) - 5):
        if data[i] == 0xFF and data[i + 1] == 0xFF and data[i + 2] == 0x01:
            n = data[i + 3] + 4
            f = data[i:i + n]
            if len(f) == n and f[4] == 0x00 and checksum_ok(f):
                return f
    return None


HOLD_HIGH = False
LISTEN_S = 0.1
USE_DTR = False   # pull the line low with DTR through a diode instead of a UART break
LOW_BAUD = 0      # >0: make the "low" by sending 00 bytes at this slow baud rate
LOW_BYTES = 1


def line_low(ser, low):
    """Idle-low control. Break jams some CH340 adapters, so --dtr uses the DTR pin
    (DTR -> 1N4004, stripe towards DTR -> signal): DTR active = pin low = line low."""
    if HOLD_HIGH or LOW_BAUD:
        return
    if USE_DTR:
        ser.dtr = low
    else:
        ser.break_condition = low


STOPBITS = None
SKIP_LOW_ONCE = False   # first poll right after --go release: no extra low bytes


def send_low(ser, nbytes):
    """Hold the line ~low by sending 00 bytes at LOW_BAUD with 1 stop bit
    (110 baud: 82 ms low, 9 ms high blip per byte; the PN servo tolerates ~20 ms highs)."""
    ser.baudrate = LOW_BAUD
    ser.stopbits = serial.STOPBITS_ONE
    t_end = time.time() + nbytes * 10.0 / LOW_BAUD
    sent = 0
    while sent < nbytes:
        chunk = min(11, nbytes - sent)          # ~1 s per chunk at 110 baud
        ser.write(b"\x00" * chunk)
        sent += chunk
        # keep the chip's buffer topped up so there is no gap between chunks
        while time.time() < t_end - (nbytes - sent) * 10.0 / LOW_BAUD - 0.3:
            time.sleep(0.02)
    ser.flush()
    while time.time() < t_end + 0.002:         # let the last byte finish shifting out
        time.sleep(0.002)
    ser.baudrate = 9600
    ser.stopbits = STOPBITS


def poll(ser, low_s=0.04, listen_s=0.15):
    """Same line timing as the PN programmer: idle LOW, 5 ms high, frame, stay high
    only ~15 ms for the reply, then back LOW (a long high looks like a bad servo
    pulse and makes the servo twitch)."""
    global SKIP_LOW_ONCE
    if SKIP_LOW_ONCE:
        SKIP_LOW_ONCE = False
    elif LOW_BAUD:
        # No DTR pin and break jams the CH340: a 00 byte at a slow baud rate keeps
        # TX low for 9 bit times (110 baud: ~82 ms), then its stop bit goes high.
        send_low(ser, LOW_BYTES)
    elif not HOLD_HIGH:
        line_low(ser, True)             # idle low
        time.sleep(low_s)
    ser.reset_input_buffer()
    line_low(ser, False)                # high: 5 ms "attention" preamble
    if not LOW_BAUD:                    # (with --lowbaud the baud switch already takes ~8 ms)
        time.sleep(0.005)
    ser.write(POLL)
    ser.flush()
    # Read our echo and the reply while the line is still high (a break on the
    # line can make Windows drop what the CH340 just received). 8 bytes at
    # 9600 8N2 ~ 9 ms, the 10-byte reply follows at once: ~30 ms is enough.
    data = b""
    deadline = time.time() + LISTEN_S
    while time.time() < deadline:
        data += ser.read(64)
    line_low(ser, True)                 # back to idle low, like the PN programmer
    return data


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port")
    ap.add_argument("--once", action="store_true")
    ap.add_argument("--fast", action="store_true", help="poll every ~50 ms")
    ap.add_argument("--hold-high", action="store_true", help="keep the line high between polls")
    ap.add_argument("--stop1", action="store_true", help="1 stop bit instead of 2")
    ap.add_argument("--dtr", action="store_true", help="pull the line low with DTR + diode (not UART break)")
    ap.add_argument("--lowbaud", type=int, default=0, metavar="BAUD",
                    help="make the low wake-up period with 00 bytes at this baud rate (e.g. 110)")
    ap.add_argument("--lowbytes", type=int, default=1, help="how many 00 bytes for --lowbaud")
    ap.add_argument("--boot-low", type=float, default=0, metavar="SEC",
                    help="hold the line solidly low (UART break) for SEC seconds while you power the servo, "
                         "then reopen the port and poll")
    ap.add_argument("--go", type=float, default=0, metavar="SEC",
                    help="hold the line low, count down 3-2-1-GO (plug servo power in on GO), "
                         "first poll SEC seconds after GO (PN programmer: 1.4)")
    ap.add_argument("--reopen", action="store_true", help="reopen the port after --boot-low")
    ap.add_argument("--hold-low", type=float, default=0, metavar="SEC",
                    help="with --lowbaud: keep the line low for SEC seconds before polling (handover test)")
    ap.add_argument("--listen", type=int, default=0, help="ms to listen (line high) after each poll")
    ap.add_argument("--debug", action="store_true", help="print every byte received")
    a = ap.parse_args()

    global HOLD_HIGH, LISTEN_S, USE_DTR, LOW_BAUD, LOW_BYTES
    HOLD_HIGH = a.hold_high
    LOW_BAUD = a.lowbaud
    LOW_BYTES = max(1, a.lowbytes)
    USE_DTR = a.dtr
    LISTEN_S = (a.listen or (20 if a.lowbaud else 100)) / 1000.0
    # 2 stop bits: the PN programmer leaves 11 bit times per byte
    ser = serial.Serial(a.port, 9600, stopbits=serial.STOPBITS_ONE if a.stop1 else serial.STOPBITS_TWO,
                        timeout=0.01)
    global STOPBITS
    STOPBITS = ser.stopbits
    ser.dtr = False
    if a.hold_low and LOW_BAUD:
        print("Holding the line LOW for %.0f s (do the handover now)..." % a.hold_low)
        send_low(ser, int(a.hold_low * LOW_BAUD / 10))
        print("Done, polling now.")
    if a.go:
        ser.break_condition = True
        print("Line held LOW. Get ready to plug the servo power in on GO.")
        time.sleep(2.0)
        for k in (3, 2, 1):
            print("  %d..." % k); time.sleep(1.0)
        print("  GO!  <-- plug in now\a")
        t_go = time.time()
        while time.time() < t_go + a.go - 0.12:   # first frame ~0.12 s after release
            time.sleep(0.005)
        ser.break_condition = False
        global SKIP_LOW_ONCE
        SKIP_LOW_ONCE = True
        print("Released %.2f s after GO, polling." % (time.time() - t_go))
    if a.boot_low:
        # The servo picks programmer mode at power-up if the line is quietly LOW
        # (capture 44: low from power-on, first poll 1.4 s later is answered).
        ser.break_condition = True
        print("Line held LOW for %.0f s: plug the servo power in NOW (within the first 1-2 s)." % a.boot_low)
        t_end = time.time() + a.boot_low
        while time.time() < t_end:
            print("  %.1f s left...  " % (t_end - time.time()), end="\r")
            time.sleep(0.1)
        ser.break_condition = False
        if a.reopen:
            ser.close()             # break can jam the CH340: reopen to clear it
            time.sleep(0.05)
            ser.open()
        elif LOW_BAUD:
            send_low(ser, 1)        # straight back to low, no high gap
        print("\nReleased, polling now.")
    line_low(ser, True)
    print("Polling %s every 0.3 s. Power the servo on now if you are testing the power-up window." % a.port)
    n = ok = echoes = 0
    t0 = time.time()
    try:
        while True:
            data = poll(ser, 0.01) if a.fast else poll(ser)
            if a.debug:
                print("         got %d bytes: %s" % (len(data), data.hex(" ").upper()))
            n += 1
            # our own bytes come back too (TX and RX are on the same wire); there
            # may be a stray 00 before them from the line going low -> high
            pos = data.find(POLL)
            seen = pos >= 0
            rest = data[pos + len(POLL):] if seen else data
            if seen:
                echoes += 1
            reply = find_reply(rest)
            if reply:
                ok += 1
                print("%6.1f s  REPLY: %s" % (time.time() - t0, reply.hex(" ").upper()))
            elif rest.strip(b"\x00"):
                print("%6.1f s  other: %s" % (time.time() - t0, rest.hex(" ").upper()))
            elif not a.fast:
                echo = "own poll seen" if seen else "own poll NOT seen (check RXD wire)"
                print("%6.1f s  no answer (%s)" % (time.time() - t0, echo))
            if a.once:
                break
            if not a.fast and not LOW_BAUD:
                time.sleep(max(0.0, 0.3 - 0.18))
            elif n % 40 == 0:
                warn = "" if echoes else "   <- own poll never seen: check the RXD wire"
                print("%6.1f s  ... %d polls, %d replies, own poll seen %d%s" % (time.time() - t0, n, ok, echoes, warn))
    except KeyboardInterrupt:
        pass
    finally:
        line_low(ser, True)
        ser.close()
    print("%d polls, %d replies, own poll seen %d times" % (n, ok, echoes))


if __name__ == "__main__":
    main()
