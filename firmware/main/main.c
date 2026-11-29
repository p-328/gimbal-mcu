#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_wifi.h"

#include "wifi_credentials.h"
#include "camera_driver.h"
#include "servo_driver.h"
#include "gimbal_controller.h"

static const char *TAG = "GIMBAL_MAIN";

#if FREENOVE_BOARD_MODEL == 3
#define BLINK_LED_GPIO      GPIO_NUM_33
#else
#define BLINK_LED_GPIO      GPIO_NUM_2
#endif

/* Set to 1 for Wi-Fi HTTP MJPEG Stream + Servo LQR Sweep Demo,
 * or 0 for On-Board Grayscale Vision Centroid Tracking + 200 Hz LQR Servo Tracking */
#define ENABLE_WIFI_MJPEG_STREAM 1

/* Set to 1 to emit CSV telemetry lines (HIL_CSV,t_s,yaw,yaw_ref,yaw_rate,u_yaw,pitch,pitch_ref,pitch_rate,u_pitch)
 * over UART0 for recording and plotting real ESP32 HIL runs with simulation/plot_hil_telemetry.py */
#define ENABLE_HIL_CSV_TELEMETRY 1

static gimbal_controller_t g_gimbal;

/* Task 1: Blink the onboard status LED */
static void blink_task(void *pvParameters)
{
    gpio_reset_pin(BLINK_LED_GPIO);
    gpio_set_direction(BLINK_LED_GPIO, GPIO_MODE_OUTPUT);

    int led_state = 0;
    while (1) {
        led_state = !led_state;
        gpio_set_level(BLINK_LED_GPIO, led_state);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

/* Task 2 (Core 1): 200 Hz (5 ms) Hard-Real-Time DLQR + ZOH Gimbal Control Loop & Servo Driver */
static void gimbal_control_task(void *pvParameters)
{
    TickType_t last_wake = xTaskGetTickCount();
    TickType_t period_ticks = pdMS_TO_TICKS(5); /* 5 ms = 200 Hz (requires CONFIG_FREERTOS_HZ=1000) */
    if (period_ticks == 0) {
        period_ticks = 1;
    }
    uint32_t step_count = 0;

    while (1) {
        /* In JPEG streaming mode, cycle the reference target every 4.0 seconds (-45 deg -> 0 -> +45 deg)
         * so you can watch the DLQR state-space controller and physical SM-S2309S servo respond! */
#if ENABLE_WIFI_MJPEG_STREAM
        if (step_count % 800 == 0) {
            static const float demo_targets[] = { -0.785398f, 0.0f, 0.785398f, 0.0f };
            float next_ref = demo_targets[(step_count / 800) % 4];
            gimbal_controller_set_ref(&g_gimbal, next_ref, -next_ref * 0.5f);
            ESP_LOGI(TAG, "[DLQR Step] New Target Yaw Ref: %+.2f rad (%+.1f deg)",
                     next_ref, next_ref * 57.29578f);
        }
#endif

        /* 1. Run 1 step of esp-dsp DLQR + ZOH State-Space Physics at 200 Hz (dt = 5 ms) */
        gimbal_controller_step(&g_gimbal);

        /* 2. Update the physical SM-S2309S servo PWM at 50 Hz (every 4th step = 20 ms period) */
        if (step_count % 4 == 0) {
            servo_driver_set_angle_rad(g_gimbal.x[0]);
#if ENABLE_HIL_CSV_TELEMETRY
            printf("HIL_CSV,%.3f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f\n",
                   (double)(step_count * GIMBAL_DT),
                   (double)g_gimbal.x[0], (double)g_gimbal.x_ref[0],
                   (double)g_gimbal.x[1], (double)g_gimbal.u[0],
                   (double)g_gimbal.x[2], (double)g_gimbal.x_ref[2],
                   (double)g_gimbal.x[3], (double)g_gimbal.u[1]);
#endif
        }

        /* 3. Log state-space telemetry at 2 Hz */
        if (step_count % 100 == 0) {
            ESP_LOGI(TAG, "Yaw: %+.3f rad (Ref: %+.3f) | Rate: %+.3f rad/s | Torque u_y: %+.4f N*m",
                     g_gimbal.x[0], g_gimbal.x_ref[0], g_gimbal.x[1], g_gimbal.u[0]);
        }

        step_count++;
        vTaskDelayUntil(&last_wake, period_ticks);
    }
}

#if !ENABLE_WIFI_MJPEG_STREAM
/* Task 3 (Core 0): On-board Grayscale Camera Target Tracker feeding x_ref into the 200 Hz DLQR controller */
static void camera_tracking_task(void *pvParameters)
{
    camera_target_t target;
    while (1) {
        if (camera_driver_get_target(&target) == ESP_OK && target.target_detected) {
            gimbal_controller_set_ref(&g_gimbal, target.yaw_ref_rad, target.pitch_ref_rad);
        }
        vTaskDelay(1);
    }
}
#endif

static void on_wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        ESP_LOGW(TAG, "Wi-Fi disconnected, retrying...");
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)data;
        ESP_LOGI(TAG, "====================================================");
        ESP_LOGI(TAG, "Wi-Fi Connected! Open http://" IPSTR " in browser", IP2STR(&event->ip_info.ip));
        ESP_LOGI(TAG, "====================================================");
    }
}

static void init_wifi_sta(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &on_wifi_event, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &on_wifi_event, NULL, NULL));

    wifi_config_t wifi_cfg = {
        .sta = {
            .ssid = WIFI_SSID,
            .password = WIFI_PASS,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_cfg));
    ESP_ERROR_CHECK(esp_wifi_start());
}

void app_main(void)
{
    ESP_LOGI(TAG, "Starting Modular Gimbal MCU Firmware (Camera + Servo + esp-dsp DLQR)...");

    /* 1. Start Status LED Blink Task */
    xTaskCreate(blink_task, "blink_task", 2048, NULL, 5, NULL);

    /* 2. Initialize SM-S2309S Servo PWM Driver on GPIO 13 & DLQR State-Space Controller */
    ESP_ERROR_CHECK(servo_driver_init(SERVO_DEFAULT_GPIO));
    gimbal_controller_init(&g_gimbal, 0.098f); /* 0.098 N*m (1.0 kg*cm) SM-S2309S stall torque limit */

    /* 3. Start 200 Hz Real-Time DLQR + ZOH Control Loop pinned to Core 1 */
    xTaskCreatePinnedToCore(gimbal_control_task, "gimbal_ctrl", 4096, NULL, 6, NULL, 1);

    /* 4. Initialize Camera Driver & Wi-Fi Stream (or Grayscale Vision Target Tracker) */
#if ENABLE_WIFI_MJPEG_STREAM
    init_wifi_sta();
    if (camera_driver_init(true) == ESP_OK) {
        camera_driver_start_stream_server();
    }
#else
    if (camera_driver_init(false) == ESP_OK) {
        xTaskCreatePinnedToCore(camera_tracking_task, "cam_track", 4096, NULL, 5, NULL, 0);
    }
#endif
}
