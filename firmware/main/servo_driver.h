#ifndef SERVO_DRIVER_H
#define SERVO_DRIVER_H

#include "esp_err.h"
#include "driver/gpio.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SERVO_DEFAULT_GPIO      GPIO_NUM_13
#define SERVO_MIN_ANGLE_RAD     (-1.57079632679f) /* -90 deg (-pi/2) */
#define SERVO_MAX_ANGLE_RAD     ( 1.57079632679f) /* +90 deg (+pi/2) */

/**
 * @brief Initialize ESP32 LEDC 50 Hz PWM timer and channel for the SM-S2309S servo.
 *        Uses LEDC_TIMER_1 / LEDC_CHANNEL_1 so it does not conflict with camera XCLK.
 *
 * @param gpio_num GPIO pin connected to the servo orange PWM signal wire (e.g., GPIO_NUM_13)
 * @return esp_err_t ESP_OK on success
 */
esp_err_t servo_driver_init(gpio_num_t gpio_num);

/**
 * @brief Command the SM-S2309S servo to a target angle in radians [-pi/2, +pi/2].
 *
 * @param angle_rad Target angle in radians (clamped to [-pi/2, +pi/2])
 * @return esp_err_t ESP_OK on success
 */
esp_err_t servo_driver_set_angle_rad(float angle_rad);

#ifdef __cplusplus
}
#endif

#endif /* SERVO_DRIVER_H */
