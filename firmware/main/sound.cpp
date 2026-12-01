// Speaker alerts on IO5 (LM386 on the aux board, through an NPN). Each beep is a
// 50% square wave from LEDC timer 1 / channel 2, never the motor PWM. Afterwards
// the pin goes back to plain GPIO for the halt indicator.

#include "sound.h"

#include <cstdint>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "navi_pins.h"

namespace navi {

static const char* TAG = "sound";

static constexpr ledc_mode_t MODE = LEDC_LOW_SPEED_MODE;
static constexpr ledc_timer_t TIMER = LEDC_TIMER_1;
static constexpr ledc_channel_t CHANNEL = LEDC_CHANNEL_2;
static constexpr uint32_t DUTY = 512;           // 50% of 10 bit

// One step of an alert: a tone, or silence when hz is 0.
struct Step {
    uint32_t hz;
    int ms;
};

static const Step START_STEPS[] = {
    {1000, 80}, {0, 40}, {1500, 80}, {0, 40}, {2000, 140},
};
static const Step CUT_STEPS[] = {
    {2000, 120}, {0, 100}, {2000, 120}, {0, 100}, {2000, 120},
};
static const Step ESTOP_STEPS[] = {
    {2000, 1500},
};

struct Pattern {
    const char* name;
    const Step* steps;
    int count;
};

#define NAVI_PATTERN(name, steps) {name, steps, sizeof(steps) / sizeof(steps[0])}
static const Pattern PATTERNS[] = {
    {"none", nullptr, 0},
    NAVI_PATTERN("start", START_STEPS),
    NAVI_PATTERN("cut", CUT_STEPS),
    NAVI_PATTERN("estop", ESTOP_STEPS),
};
#undef NAVI_PATTERN

static constexpr int REQ_TONES = -1;

static QueueHandle_t s_queue = nullptr;
static volatile bool s_busy = false;
static volatile bool s_abort = false;     // set by ESTOP to cut a sound short

static bool setup_pin(uint32_t hz) {
    ledc_timer_config_t t = {};
    t.speed_mode = MODE;
    t.duty_resolution = LEDC_TIMER_10_BIT;
    t.timer_num = TIMER;
    t.freq_hz = hz;
    t.clk_cfg = LEDC_AUTO_CLK;
    if (ledc_timer_config(&t) != ESP_OK) {
        ESP_LOGW(TAG, "LEDC timer setup failed at %lu Hz", (unsigned long)hz);
        return false;
    }
    ledc_channel_config_t c = {};
    c.gpio_num = NAVI_BUZZER_PIN;
    c.speed_mode = MODE;
    c.channel = CHANNEL;
    c.timer_sel = TIMER;
    c.duty = 0;
    c.hpoint = 0;
    return ledc_channel_config(&c) == ESP_OK;
}

// Give the pin back to plain GPIO, as speaker_tone does.
static void release_pin() {
    ledc_stop(MODE, CHANNEL, 0);
    gpio_reset_pin(NAVI_BUZZER_PIN);
    gpio_set_direction(NAVI_BUZZER_PIN, GPIO_MODE_OUTPUT);
    gpio_set_level(NAVI_BUZZER_PIN, 0);
}

static void set_duty(uint32_t duty) {
    ledc_set_duty(MODE, CHANNEL, duty);
    ledc_update_duty(MODE, CHANNEL);
}

// Waits ms in 10 ms slices. False if an ESTOP cut the sound short.
static bool wait_ms(int ms) {
    for (int left = ms; left > 0; left -= 10) {
        if (s_abort) {
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(left < 10 ? left : 10));
    }
    return !s_abort;
}

// One tone, or silence for hz 0. False if cut short.
static bool tone(uint32_t hz, int ms) {
    if (hz > 0) {
        ledc_set_freq(MODE, TIMER, hz);
        set_duty(DUTY);
    }
    const bool done = wait_ms(ms);
    set_duty(0);
    return done;
}

static bool play_pattern(const Pattern& p) {
    for (int i = 0; i < p.count; ++i) {
        if (!tone(p.steps[i].hz, p.steps[i].ms)) {
            return false;
        }
    }
    return true;
}

static void play_tones() {
    const uint32_t steady[3] = {440, 1000, 2000};
    for (uint32_t hz : steady) {
        ESP_LOGI(TAG, "tone %lu Hz, 1 s", (unsigned long)hz);
        if (!tone(hz, 1000) || !wait_ms(300)) {
            return;
        }
    }
    ESP_LOGI(TAG, "sweep 200 to 4000 Hz");
    for (uint32_t hz = 200; hz <= 4000; hz += 50) {
        if (!tone(hz, 30)) {
            return;
        }
    }
    for (int a = (int)Alert::START; a <= (int)Alert::ESTOP; ++a) {
        if (!wait_ms(600)) {
            return;
        }
        ESP_LOGI(TAG, "alert %s", PATTERNS[a].name);
        if (!play_pattern(PATTERNS[a])) {
            return;
        }
    }
}

static void sound_task(void* arg) {
    (void)arg;
    int req = 0;
    while (true) {
        if (xQueueReceive(s_queue, &req, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        s_abort = false;
        if (setup_pin(1000)) {
            if (req == REQ_TONES) {
                play_tones();
            } else if (req > 0 && req <= (int)Alert::ESTOP) {
                play_pattern(PATTERNS[req]);
            }
            release_pin();
        }
        // An ESTOP queued behind this sound keeps the speaker busy.
        if (uxQueueMessagesWaiting(s_queue) == 0) {
            s_busy = false;
        }
    }
}

void sound_init() {
    s_queue = xQueueCreate(2, sizeof(int));
    xTaskCreate(sound_task, "sound", 3072, nullptr, 3, nullptr);
    ESP_LOGI(TAG, "ready: alerts start, cut, estop; tones");
}

static bool request(int req, bool interrupt) {
    if (s_queue == nullptr) {
        return false;
    }
    if (s_busy) {
        if (!interrupt) {
            ESP_LOGI(TAG, "busy, %s dropped",
                     req == REQ_TONES ? "tones" : PATTERNS[req].name);
            return false;
        }
        s_abort = true;           // the playing sound stops within 10 ms
    }
    s_busy = true;
    return xQueueSend(s_queue, &req, 0) == pdTRUE;
}

bool sound_alert(Alert alert) {
    const int req = (int)alert;
    if (req <= 0 || req > (int)Alert::ESTOP) {
        return false;
    }
    ESP_LOGI(TAG, "alert %s", PATTERNS[req].name);
    return request(req, alert == Alert::ESTOP);
}

bool sound_tones() {
    return request(REQ_TONES, false);
}

bool sound_busy() {
    return s_busy;
}

}  // namespace navi
