// Voice test for the speaker on the aux board.
//
// Plays a short spoken clip (main/voice.raw, made by make_voice.py) on IO5.
// IO5 has no DAC, so this fakes one: LEDC runs a fast PWM (78 kHz, too high
// to hear) and a timer changes its duty 16000 times a second to follow the
// audio samples. The speaker can't follow 78 kHz, so it only moves with the
// slow changes in duty, which are the voice.
//
// The relays (IO14) hold the joystick cut the whole time. Nothing else is driven.

#include <cstdint>
#include <cstdio>

#include "driver/gpio.h"
#include "driver/gptimer.h"
#include "driver/ledc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static constexpr gpio_num_t SPEAKER_PIN = GPIO_NUM_5;
static constexpr gpio_num_t RELAY_PIN = GPIO_NUM_14;
static constexpr int RELAY_CUT = 1;          // NAVI_RELAY_CUT in firmware/main/navi_pins.h

static constexpr ledc_mode_t MODE = LEDC_LOW_SPEED_MODE;
static constexpr ledc_timer_t TIMER = LEDC_TIMER_0;
static constexpr ledc_channel_t CHANNEL = LEDC_CHANNEL_0;
static constexpr uint32_t PWM_HZ = 78125;      // 8 bit duty, above hearing
static constexpr uint32_t SAMPLE_HZ = 16000;   // must match make_voice.py

extern const uint8_t voice_start[] asm("_binary_voice_raw_start");
extern const uint8_t voice_end[] asm("_binary_voice_raw_end");

static volatile size_t s_pos = 0;
static volatile bool s_playing = false;

static void set_duty(uint32_t duty) {
    ledc_set_duty(MODE, CHANNEL, duty);
    ledc_update_duty(MODE, CHANNEL);
}

// Runs 16000 times a second while playing: next sample becomes the duty.
static bool on_sample(gptimer_handle_t, const gptimer_alarm_event_data_t*, void*) {
    if (!s_playing) {
        return false;
    }
    const size_t len = voice_end - voice_start;
    if (s_pos >= len) {
        s_playing = false;
        set_duty(0);                 // idle with the transistor off
        return false;
    }
    const size_t pos = s_pos;
    s_pos = pos + 1;
    set_duty(voice_start[pos]);
    return false;
}

extern "C" void app_main() {
    gpio_config_t out = {};
    out.pin_bit_mask = 1ULL << RELAY_PIN;
    out.mode = GPIO_MODE_OUTPUT;
    gpio_config(&out);
    gpio_set_level(RELAY_PIN, RELAY_CUT);  // joystick stays cut

    ledc_timer_config_t t = {};
    t.speed_mode = MODE;
    t.duty_resolution = LEDC_TIMER_8_BIT;
    t.timer_num = TIMER;
    t.freq_hz = PWM_HZ;
    t.clk_cfg = LEDC_AUTO_CLK;
    ESP_ERROR_CHECK(ledc_timer_config(&t));

    ledc_channel_config_t c = {};
    c.gpio_num = SPEAKER_PIN;
    c.speed_mode = MODE;
    c.channel = CHANNEL;
    c.timer_sel = TIMER;
    c.duty = 0;
    ESP_ERROR_CHECK(ledc_channel_config(&c));

    gptimer_handle_t timer = nullptr;
    gptimer_config_t tc = {};
    tc.clk_src = GPTIMER_CLK_SRC_DEFAULT;
    tc.direction = GPTIMER_COUNT_UP;
    tc.resolution_hz = 4000000;      // 0.25 us ticks, so 16 kHz divides exactly
    ESP_ERROR_CHECK(gptimer_new_timer(&tc, &timer));

    gptimer_event_callbacks_t cbs = {};
    cbs.on_alarm = on_sample;
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(timer, &cbs, nullptr));

    gptimer_alarm_config_t ac = {};
    ac.alarm_count = 4000000 / SAMPLE_HZ;   // 62.5 us
    ac.reload_count = 0;
    ac.flags.auto_reload_on_alarm = true;
    ESP_ERROR_CHECK(gptimer_set_alarm_action(timer, &ac));
    ESP_ERROR_CHECK(gptimer_enable(timer));
    ESP_ERROR_CHECK(gptimer_start(timer));

    const size_t len = voice_end - voice_start;
    printf("voice test on IO%d, relay IO%d cut, clip %u samples (%.1f s)\n",
           SPEAKER_PIN, RELAY_PIN, (unsigned)len, len / (float)SAMPLE_HZ);

    for (int round = 1;; ++round) {
        printf("--- round %d: playing voice ---\n", round);
        s_pos = 0;
        s_playing = true;
        while (s_playing) {
            vTaskDelay(pdMS_TO_TICKS(50));
        }
        printf("done, silence for 3 s\n");
        vTaskDelay(pdMS_TO_TICKS(3000));
    }
}
