#include "camera_driver.h"
#include <stdio.h>
#include <string.h>
#include "esp_camera.h"
#include "esp_http_server.h"
#include "esp_log.h"

static const char *TAG = "CAMERA_DRIVER";

/* Approximate OV2640 horizontal & vertical field-of-view in radians (~60 deg H, ~45 deg V) */
#define CAM_FOV_H_RAD  (1.04719755f) /* 60 deg in rad */
#define CAM_FOV_V_RAD  (0.78539816f) /* 45 deg in rad */

#if FREENOVE_BOARD_MODEL == 1
/* --- Freenove ESP32-WROVER CAM Pinout --- */
#define CAM_PIN_PWDN        -1
#define CAM_PIN_RESET       -1
#define CAM_PIN_XCLK        21
#define CAM_PIN_SIOD        26
#define CAM_PIN_SIOC        27
#define CAM_PIN_D7          35
#define CAM_PIN_D6          34
#define CAM_PIN_D5          39
#define CAM_PIN_D4          36
#define CAM_PIN_D3          19
#define CAM_PIN_D2          18
#define CAM_PIN_D1          5
#define CAM_PIN_D0          4
#define CAM_PIN_VSYNC       25
#define CAM_PIN_HREF        23
#define CAM_PIN_PCLK        22

#elif FREENOVE_BOARD_MODEL == 2
/* --- Freenove ESP32-S3-WROOM CAM Pinout --- */
#define CAM_PIN_PWDN        -1
#define CAM_PIN_RESET       -1
#define CAM_PIN_XCLK        15
#define CAM_PIN_SIOD        4
#define CAM_PIN_SIOC        5
#define CAM_PIN_D7          16
#define CAM_PIN_D6          17
#define CAM_PIN_D5          18
#define CAM_PIN_D4          12
#define CAM_PIN_D3          10
#define CAM_PIN_D2          8
#define CAM_PIN_D1          9
#define CAM_PIN_D0          11
#define CAM_PIN_VSYNC       6
#define CAM_PIN_HREF        7
#define CAM_PIN_PCLK        13

#elif FREENOVE_BOARD_MODEL == 3
/* --- AI-Thinker ESP32-CAM Pinout --- */
#define CAM_PIN_PWDN        32
#define CAM_PIN_RESET       -1
#define CAM_PIN_XCLK        0
#define CAM_PIN_SIOD        26
#define CAM_PIN_SIOC        27
#define CAM_PIN_D7          35
#define CAM_PIN_D6          34
#define CAM_PIN_D5          39
#define CAM_PIN_D4          36
#define CAM_PIN_D3          21
#define CAM_PIN_D2          19
#define CAM_PIN_D1          18
#define CAM_PIN_D0          5
#define CAM_PIN_VSYNC       25
#define CAM_PIN_HREF        23
#define CAM_PIN_PCLK        22
#endif

esp_err_t camera_driver_init(bool jpeg_stream_mode)
{
    camera_config_t config = {
        .pin_pwdn     = CAM_PIN_PWDN,
        .pin_reset    = CAM_PIN_RESET,
        .pin_xclk     = CAM_PIN_XCLK,
        .pin_sccb_sda = CAM_PIN_SIOD,
        .pin_sccb_scl = CAM_PIN_SIOC,
        .pin_d7       = CAM_PIN_D7,
        .pin_d6       = CAM_PIN_D6,
        .pin_d5       = CAM_PIN_D5,
        .pin_d4       = CAM_PIN_D4,
        .pin_d3       = CAM_PIN_D3,
        .pin_d2       = CAM_PIN_D2,
        .pin_d1       = CAM_PIN_D1,
        .pin_d0       = CAM_PIN_D0,
        .pin_vsync    = CAM_PIN_VSYNC,
        .pin_href     = CAM_PIN_HREF,
        .pin_pclk     = CAM_PIN_PCLK,

        .xclk_freq_hz = 20000000,
        .ledc_timer   = LEDC_TIMER_0,
        .ledc_channel = LEDC_CHANNEL_0,

        .pixel_format = jpeg_stream_mode ? PIXFORMAT_JPEG : PIXFORMAT_GRAYSCALE,
        .frame_size   = FRAMESIZE_QVGA, /* 320x240 @ ~30 FPS */
        .jpeg_quality = 12,
        .fb_count     = 2,
        .fb_location  = CAMERA_FB_IN_PSRAM,
        .grab_mode    = CAMERA_GRAB_LATEST,
    };

    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "PSRAM camera init failed (0x%x), falling back to DRAM QQVGA...", err);
        config.fb_count    = 1;
        config.fb_location = CAMERA_FB_IN_DRAM;
        config.frame_size  = FRAMESIZE_QQVGA;
        err = esp_camera_init(&config);
    }

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "OV2640 Camera driver initialized (%s mode).",
                 jpeg_stream_mode ? "JPEG Stream" : "Grayscale Tracking");
    }
    return err;
}

static esp_err_t mjpeg_stream_handler(httpd_req_t *req)
{
    static const char *STREAM_TYPE = "multipart/x-mixed-replace;boundary=frame";
    static const char *BOUNDARY = "\r\n--frame\r\n";
    char part_hdr[64];

    httpd_resp_set_type(req, STREAM_TYPE);

    while (1) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) {
            return ESP_FAIL;
        }

        int hlen = snprintf(part_hdr, sizeof(part_hdr),
                            "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
                            (unsigned)fb->len);

        esp_err_t res = httpd_resp_send_chunk(req, BOUNDARY, strlen(BOUNDARY));
        if (res == ESP_OK) {
            res = httpd_resp_send_chunk(req, part_hdr, hlen);
        }
        if (res == ESP_OK) {
            res = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
        }

        esp_camera_fb_return(fb);

        if (res != ESP_OK) {
            break;
        }
    }
    return ESP_OK;
}

esp_err_t camera_driver_start_stream_server(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    httpd_handle_t server = NULL;
    esp_err_t err = httpd_start(&server, &config);
    if (err == ESP_OK) {
        httpd_uri_t stream_uri = {
            .uri      = "/",
            .method   = HTTP_GET,
            .handler  = mjpeg_stream_handler,
            .user_ctx = NULL
        };
        httpd_register_uri_handler(server, &stream_uri);
        ESP_LOGI(TAG, "HTTP MJPEG Stream Server started on port %d", config.server_port);
    }
    return err;
}

esp_err_t camera_driver_get_target(camera_target_t *out_target)
{
    if (!out_target) {
        return ESP_ERR_INVALID_ARG;
    }

    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
        return ESP_FAIL;
    }

    uint64_t sum_intensity = 0;
    uint64_t weighted_x = 0;
    uint64_t weighted_y = 0;
    uint64_t bright_weight = 0;
    const uint8_t threshold = 200;

    for (size_t y = 0; y < fb->height; y += 2) {
        const uint8_t *row = fb->buf + (y * fb->width);
        for (size_t x = 0; x < fb->width; x += 2) {
            uint8_t px = row[x];
            sum_intensity += px;
            if (px >= threshold) {
                uint8_t w = (px - threshold) + 1;
                weighted_x += (uint64_t)x * w;
                weighted_y += (uint64_t)y * w;
                bright_weight += w;
            }
        }
    }

    size_t sampled_pixels = (fb->width / 2) * (fb->height / 2);
    float half_w = (float)fb->width * 0.5f;
    float half_h = (float)fb->height * 0.5f;

    out_target->avg_brightness = (float)sum_intensity / (float)sampled_pixels;

    if (bright_weight > 20) {
        out_target->target_detected = true;
        out_target->centroid_x_px   = (float)weighted_x / (float)bright_weight;
        out_target->centroid_y_px   = (float)weighted_y / (float)bright_weight;
    } else {
        out_target->target_detected = false;
        out_target->centroid_x_px   = half_w;
        out_target->centroid_y_px   = half_h;
    }

    /* Map pixel offset [-1, +1] to physical target angles [-FOV/2, +FOV/2] in radians */
    float norm_x = (out_target->centroid_x_px - half_w) / half_w;
    float norm_y = (half_h - out_target->centroid_y_px) / half_h;
    out_target->yaw_ref_rad   = norm_x * (CAM_FOV_H_RAD * 0.5f);
    out_target->pitch_ref_rad = norm_y * (CAM_FOV_V_RAD * 0.5f);

    esp_camera_fb_return(fb);
    return ESP_OK;
}
