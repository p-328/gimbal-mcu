#include "servo_driver.h"
#include "driver/ledc.h"
#include "esp_log.h"

static const char *TAG = "SERVO_DRIVER";

#define SERVO_LEDC_TIMER    LEDC_TIMER_2
#define SERVO_LEDC_CHANNEL  LEDC_CHANNEL_2
#ifdef SOC_LEDC_SUPPORT_HS_MODE
#define SERVO_LEDC_MODE     LEDC_HIGH_SPEED_MODE
#else
#define SERVO_LEDC_MODE     LEDC_LOW_SPEED_MODE
#endif
#define SERVO_PWM_RES       LEDC_TIMER_14_BIT   /* 16384 ticks per 20,000 us (~1.22 us/tick) */
#define SERVO_MIN_PULSE_US  500.0f              /* -90 deg (-pi/2 rad) */
#define SERVO_MAX_PULSE_US  2400.0f             /* +90 deg (+pi/2 rad) */
#define SERVO_PERIOD_US     20000.0f            /* 50 Hz = 20,000 us */

esp_err_t servo_driver_init(gpio_num_t gpio_num)
{
    ledc_timer_config_t timer_cfg = {
        .speed_mode      = SERVO_LEDC_MODE,
        .duty_resolution = SERVO_PWM_RES,
        .timer_num       = SERVO_LEDC_TIMER,
        .freq_hz         = 50,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    esp_err_t err = ledc_timer_config(&timer_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure LEDC timer: 0x%x", err);
        return err;
    }

    ledc_channel_config_t ch_cfg = {
        .gpio_num   = gpio_num,
        .speed_mode = SERVO_LEDC_MODE,
        .channel    = SERVO_LEDC_CHANNEL,
        .timer_sel  = SERVO_LEDC_TIMER,
        .duty       = 0,
        .hpoint     = 0,
    };
    err = ledc_channel_config(&ch_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure LEDC channel: 0x%x", err);
        return err;
    }

    /* Center the servo at 0.0 rad on startup */
    servo_driver_set_angle_rad(0.0f);
    ESP_LOGI(TAG, "SM-S2309S Servo initialized on GPIO %d (50 Hz, 14-bit PWM)", (int)gpio_num);
    return ESP_OK;
}

esp_err_t servo_driver_set_angle_rad(float angle_rad)
{
    if (angle_rad < SERVO_MIN_ANGLE_RAD) {
        angle_rad = SERVO_MIN_ANGLE_RAD;
    } else if (angle_rad > SERVO_MAX_ANGLE_RAD) {
        angle_rad = SERVO_MAX_ANGLE_RAD;
    }

    float norm = (angle_rad - SERVO_MIN_ANGLE_RAD) / (SERVO_MAX_ANGLE_RAD - SERVO_MIN_ANGLE_RAD);
    float pulse_us = SERVO_MIN_PULSE_US + norm * (SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US);
    uint32_t duty = (uint32_t)((pulse_us / SERVO_PERIOD_US) * (float)(1 << SERVO_PWM_RES));

    esp_err_t err = ledc_set_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL, duty);
    if (err == ESP_OK) {
        err = ledc_update_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL);
    }
    return err;
}
