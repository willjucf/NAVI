"""Send a few console commands to the ESP32 and print its replies (no reset)."""
import os, sys, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
from esp_serial import open_esp_serial

cmds = sys.argv[1:] or ["status", "i2cscan", "beep"]
link = open_esp_serial(timeout=0.1)

def listen(sec):
    end = time.time() + sec; buf = b""
    while time.time() < end:
        buf += link.read(4096)
    print(buf.decode(errors="replace"), end="")

print("=== idle output (3 s) ==="); listen(3)
for c in cmds:
    print("\n=== >>> %s ===" % c)
    link.write((c + "\n").encode()); listen(3)
link.close()
