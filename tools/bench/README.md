# Bench tools

One-off checks used while bringing up the boards. None of them are needed to run NAVI.

| File | What it does |
|---|---|
| `esp_probe.py` | sends a few console commands over the CP2102 and prints the replies |
| `listen.py` | prints raw serial from the CP2102 without resetting the ESP32 |
| `ble_probe.py` | scans for `NAVI-ESP32` over Bluetooth, listens, sends commands |
| `speaker_test/` | ESP-IDF app: tones and a sweep on the aux-board speaker (IO5) |
| `voice_test/` | ESP-IDF app: plays a recorded clip on IO5 through PWM |
| `play_voice.sh` | converts a recording, builds and flashes `voice_test` |

`speaker_test` and `voice_test` replace the NAVI firmware on the ESP32 until
`firmware/` is flashed back. Both keep the joystick cut. `voice_test` needs
`main/voice.raw` from `make_voice.py <recording>`; recordings are not in the repo.
