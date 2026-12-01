// Bench test for the speaker on the aux board.
//
// The amplifier input is on IO5 (NAVI_BUZZER_PIN in firmware/main/navi_pins.h).
// A speaker needs a changing signal, so a steady high from gpio_set_level only
// gives a click. This plays square wave tones from LEDC at 50 % duty instead,
// in a loop, and prints each step so you can match what you hear to the log.
//
// The relays (IO14) hold the joystick cut the whole time. Nothing else is driven.

#include <cstdint>
#include <cstdio>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static constexpr gpio_num_t SPEAKER_PIN = GPIO_NUM_5;
static constexpr gpio_num_t RELAY_PIN = GPIO_NUM_14;
static constexpr int RELAY_CUT = 1;          // NAVI_RELAY_CUT in firmware/main/navi_pins.h

static constexpr ledc_mode_t MODE = LEDC_LOW_SPEED_MODE;
static constexpr ledc_timer_t TIMER = LEDC_TIMER_0;
static constexpr ledc_channel_t CHANNEL = LEDC_CHANNEL_0;
static constexpr uint32_t HALF_DUTY = 512;   // of 1024, 10 bit resolution

static void tone(uint32_t hz) {
    ledc_set_freq(MODE, TIMER, hz);
    ledc_set_duty(MODE, CHANNEL, HALF_DUTY);
    ledc_update_duty(MODE, CHANNEL);
}

static void silence() {
    ledc_set_duty(MODE, CHANNEL, 0);
    ledc_update_duty(MODE, CHANNEL);
}

static void play(uint32_t hz, int ms) {
    printf("tone %lu Hz for %d ms\n", (unsigned long)hz, ms);
    tone(hz);
    vTaskDelay(pdMS_TO_TICKS(ms));
    silence();
    vTaskDelay(pdMS_TO_TICKS(300));
}

extern "C" void app_main() {
    gpio_config_t out = {};
    out.pin_bit_mask = (1ULL << RELAY_PIN);
    out.mode = GPIO_MODE_OUTPUT;
    gpio_config(&out);
    gpio_set_level(RELAY_PIN, RELAY_CUT);  // joystick stays cut

    ledc_timer_config_t t = {};
    t.speed_mode = MODE;
    t.duty_resolution = LEDC_TIMER_10_BIT;
    t.timer_num = TIMER;
    t.freq_hz = 1000;
    t.clk_cfg = LEDC_AUTO_CLK;
    ledc_timer_config(&t);

    ledc_channel_config_t c = {};
    c.gpio_num = SPEAKER_PIN;
    c.speed_mode = MODE;
    c.channel = CHANNEL;
    c.timer_sel = TIMER;
    c.duty = 0;
    ledc_channel_config(&c);

    printf("speaker test on IO%d, relay IO%d cut\n", SPEAKER_PIN, RELAY_PIN);

    for (int round = 1;; ++round) {
        printf("--- round %d ---\n", round);
        play(440, 1000);
        play(1000, 1000);
        play(2000, 1000);

        printf("sweep 200 to 4000 Hz\n");
        for (uint32_t hz = 200; hz <= 4000; hz += 50) {
            tone(hz);
            vTaskDelay(pdMS_TO_TICKS(30));
        }
        silence();
        vTaskDelay(pdMS_TO_TICKS(300));

        printf("beeps\n");
        for (int i = 0; i < 3; ++i) {
            tone(1500);
            vTaskDelay(pdMS_TO_TICKS(150));
            silence();
            vTaskDelay(pdMS_TO_TICKS(150));
        }
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}
