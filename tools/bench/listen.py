"""Listen raw on the CP2102 (no reset on open) and print everything received."""
import serial, sys, time
secs = float(sys.argv[1]) if len(sys.argv) > 1 else 30
s = serial.Serial(); s.port = "/dev/ttyUSB0"; s.baudrate = 115200; s.timeout = 0.1
s.dtr = True; s.rts = False; s.open(); s.dtr = False
print("listening %ds - tap SW3 now" % secs, flush=True)
end, total = time.time() + secs, 0
while time.time() < end:
    d = s.read(1024)
    if d:
        total += len(d); sys.stdout.write(d.decode(errors="replace")); sys.stdout.flush()
print("\n== %d bytes received" % total)
