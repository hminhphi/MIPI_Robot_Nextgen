#include "led_task.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include "led_strip.h"
#include "esp_log.h"
#include <math.h>

#define LED_STRIP_GPIO_PIN 48
#define LED_STRIP_LED_COUNT 1

static const char *TAG = "LED_TASK";
static TaskHandle_t led_task_handle = NULL;
static led_strip_handle_t led_strip = NULL;

typedef enum {
    LED_STATE_GREEN,
    LED_STATE_BREATH_BLUE,
} led_state_t;

typedef struct {
    float breath_phase;
    int breath_max_brightness;
    TickType_t last_tick;
} led_anim_t;

static led_state_t current_led_state = LED_STATE_GREEN;
static led_anim_t led_anim = {0};

static void set_led_color(uint8_t r, uint8_t g, uint8_t b) {
    for (int i = 0; i < LED_STRIP_LED_COUNT; i++) {
        led_strip_set_pixel(led_strip, i, r, g, b);
    }
    led_strip_refresh(led_strip);
}

static void led_breath_blue(uint8_t max_brightness, int duration_ms) {
    for (int t = 0; t < duration_ms; t += 30) {
        float phase = (float)t / duration_ms * 3.14159f;
        uint8_t brightness = (uint8_t)(max_brightness * (0.5f - 0.5f * cosf(phase)));
        set_led_color(0, 0, brightness);
        vTaskDelay(pdMS_TO_TICKS(30));
    }
}

static void led_task(void *param) {
    app_context_t *ctx = (app_context_t *)param;
    // LED strip config
    led_strip_config_t strip_config = {
        .strip_gpio_num = LED_STRIP_GPIO_PIN,
        .max_leds = LED_STRIP_LED_COUNT,
        .led_model = LED_MODEL_WS2812,
        .color_component_format = {
            .format = {
                .r_pos = 1,
                .g_pos = 0,
                .b_pos = 2,
                .num_components = 3,
            },
        },
        .flags = {
            .invert_out = false,
        }
    };
    led_strip_spi_config_t spi_config = {
        .clk_src = SPI_CLK_SRC_DEFAULT,
        .spi_bus = SPI2_HOST,
        .flags = {
            .with_dma = true,
        }
    };
    ESP_ERROR_CHECK(led_strip_new_spi_device(&strip_config, &spi_config, &led_strip));
    ESP_LOGI(TAG, "LED strip initialized");
    set_led_color(0, 76, 0); // Green 30%
    current_led_state = LED_STATE_GREEN;
    while (1) {
        app_message_t msg;
        if (xQueueReceive(ctx->led_queue, &msg, 0) == pdTRUE) {
            if (msg.type == APP_MSG_LED_SET) {
                if (msg.code == DISPLAY_VOICE_LISTEN) {
                    current_led_state = LED_STATE_BREATH_BLUE;
                    led_anim.breath_phase = 0.0f;
                    led_anim.breath_max_brightness = 76;
                    led_anim.last_tick = xTaskGetTickCount();
                } else if (msg.code == DISPLAY_VOICE_SLEEP) {
                    current_led_state = LED_STATE_GREEN;
                    set_led_color(0, 76, 0);
                }
            }
        }
        if (current_led_state == LED_STATE_BREATH_BLUE) {
            TickType_t now = xTaskGetTickCount();
            if (now - led_anim.last_tick >= pdMS_TO_TICKS(20)) {
                // Smooth breathing using sine wave (period = 2 seconds)
                float brightness_factor = (sinf(led_anim.breath_phase) + 1.0f) * 0.5f; // 0.0 to 1.0
                uint8_t brightness = (uint8_t)(led_anim.breath_max_brightness * brightness_factor);
                set_led_color(0, 0, brightness);
                led_anim.breath_phase += 0.0628f; // ~2 second period (2*PI/100 steps)
                if (led_anim.breath_phase > 6.2832f) {
                    led_anim.breath_phase -= 6.2832f; // Keep phase in range
                }
                led_anim.last_tick = now;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void led_task_start(app_context_t *ctx) {
    xTaskCreate(led_task, "led_task", 4096, ctx, 5, &led_task_handle);
}

void led_task_stop(void) {
    if (led_task_handle) {
        vTaskDelete(led_task_handle);
        led_task_handle = NULL;
    }
    if (led_strip) {
        led_strip_clear(led_strip);
        led_strip = NULL;
    }
}
