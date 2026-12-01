#!/usr/bin/env python3
"""Turn a recording into the clip the voice test plays.

Usage: python3 make_voice.py <recording>      (mp3, m4a, wav, ogg, ...)
       python3 make_voice.py --plain <recording>
       python3 make_voice.py --drive 4 <recording>   (louder, rougher)

Writes main/voice.raw: 16 kHz, mono, unsigned 8 bit.
Rebuild the firmware afterwards (idf.py build) to pick up the new clip.

The default recipe is made for the small aux-board speaker:
  - trims silence at the start and end
  - cuts bass below 300 Hz (the speaker can't play it, it only eats headroom)
  - boosts 2-4 kHz, where the consonants that make speech clear live
  - compresses and limits, so the whole phrase is loud, not just its peak
  - soft clips (--drive, default 2.5; 1 = off) for extra loudness
--plain skips the EQ, compression and clipping (the old recipe, for comparison).
"""
import subprocess, sys
from pathlib import Path
import numpy as np

RATE = 16000                                       # must match main.cpp

args = sys.argv[1:]
plain = "--plain" in args
args = [a for a in args if a != "--plain"]
drive = 2.5
if "--drive" in args:
    i = args.index("--drive")
    drive = float(args[i + 1])
    del args[i:i + 2]
if len(args) != 1:
    sys.exit(__doc__)
src = Path(args[0])
if not src.is_file():
    sys.exit(f"no such file: {src}")

trim = ("silenceremove=start_periods=1:start_threshold=-45dB,"
        "areverse,silenceremove=start_periods=1:start_threshold=-45dB,areverse")
if plain:
    chain = f"{trim},highpass=f=250,lowpass=f=7000"
else:
    chain = (f"{trim},highpass=f=300,highpass=f=300,lowpass=f=7000,"
             "equalizer=f=3000:t=q:w=1:g=6,"
             "dynaudnorm=f=75:g=5:p=0.95:m=20,"
             "acompressor=threshold=-30dB:ratio=10:attack=2:release=80:makeup=12,"
             "alimiter=limit=0.5:attack=1:release=40")

pcm = subprocess.run(
    ["ffmpeg", "-hide_banner", "-loglevel", "error", "-i", str(src),
     "-af", chain, "-ar", str(RATE), "-ac", "1", "-f", "s16le", "-"],
    check=True, capture_output=True).stdout

x = np.frombuffer(pcm, dtype=np.int16).astype(np.float32)
if x.size == 0:
    sys.exit("recording came out empty (all silence?)")
x /= max(np.abs(x).max(), 1.0)                     # loudest point = full scale
if not plain and drive > 1:
    x = np.tanh(drive * x) / np.tanh(drive)        # soft clip: louder on average
u8 = np.clip(np.round(x * 127 + 128), 0, 255).astype(np.uint8)

rms_db = 20 * np.log10(np.sqrt(np.mean(x ** 2)) + 1e-9)
out = Path(__file__).resolve().parent / "main" / "voice.raw"
out.write_bytes(u8.tobytes())
print(f"{out}: {len(u8) / RATE:.1f} s at {RATE} Hz, "
      f"average level {rms_db:.1f} dB below full scale "
      f"({'plain' if plain else 'speaker recipe'}), from {src.name}")
