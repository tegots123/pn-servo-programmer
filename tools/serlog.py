"""serlog.py - talk to the RP2040 PN probe and save everything it prints.

  py serlog.py COM16 scope_pn.txt

Type commands (stop, scope power, scope frame, ...) and press Enter.
Everything the board prints is shown AND saved to the file. Ctrl+C to quit.
Close the Arduino Serial Monitor first (only one program can open the port).
"""
import sys, threading, time
try:
    import serial
except ImportError:
    sys.exit("pyserial is missing: py -m pip install pyserial")

if len(sys.argv) < 3:
    sys.exit(__doc__)
port, fname = sys.argv[1], sys.argv[2]
ser = serial.Serial(port, 115200, timeout=0.1)
log = open(fname, "a", encoding="utf-8")
stop = False

def reader():
    while not stop:
        data = ser.read(4096)
        if data:
            text = data.decode("utf-8", "replace")
            sys.stdout.write(text); sys.stdout.flush()
            log.write(text); log.flush()

threading.Thread(target=reader, daemon=True).start()
print("Connected to %s, saving to %s. Type a command and press Enter (Ctrl+C to quit)." % (port, fname))
try:
    while True:
        cmd = input()
        log.write("\n>>> %s\n" % cmd); log.flush()
        ser.write((cmd + "\n").encode())
except (KeyboardInterrupt, EOFError):
    pass
finally:
    stop = True
    time.sleep(0.2)
    ser.close(); log.close()
    print("\nsaved to", fname)
