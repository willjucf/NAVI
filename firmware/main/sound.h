// Speaker alerts on the aux board, square wave beeps on IO5:
//   START  rising chirp when START is pressed on the Pi's screen
//   CUT    three short beeps when a safety gate cuts a live joystick
//   ESTOP  one long beep for the E-stop button or the screen STOP
// The control loop sounds CUT and ESTOP (alert_for_change). The Pi asks for
// START and the screen STOP's ESTOP with "sound start" and "sound estop".
// One sound at a time on its own task. ESTOP cuts off whatever is playing.

#pragma once

#include "navi_logic.h"   // Alert

namespace navi {

// Start the sound task. Call once from app_main.
void sound_init();

// Queue an alert. ESTOP interrupts anything playing; any other alert is
// dropped while a sound plays. False if it was dropped.
bool sound_alert(Alert alert);

// Speaker test: 440, 1000 and 2000 Hz for 1 s each, a sweep, then each alert.
bool sound_tones();

// True while a sound plays. beep checks it so the two don't share the pin.
bool sound_busy();

}  // namespace navi
