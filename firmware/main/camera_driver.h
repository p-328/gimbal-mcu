#ifndef CAMERA_DRIVER_H
#define CAMERA_DRIVER_H

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * SELECT YOUR FREENOVE BOARD MODEL:
 *   1 = Freenove ESP32-WROVER CAM (Standard ESP32, dual-row pins, Blue LED on GPIO 2)
 *   2 = Freenove ESP32-S3-WROOM CAM (ESP32-S3, dual USB-C ports, LED on GPIO 2)
 *   3 = Classic AI-Thinker ESP32-CAM (SD card slot, Red LED on GPIO 33)
 * ========================================================================= */
#ifndef FREENOVE_BOARD_MODEL
#define FREENOVE_BOARD_MODEL 1
#endif

/**
 * @brief 2D visual target tracking measurement extracted from the camera frame.
 */
typedef struct {
    float yaw_ref_rad;      /* Target horizontal bearing angle in radians [-FOV/2, +FOV/2] */
    float pitch_ref_rad;    /* Target vertical elevation angle in radians [-FOV/2, +FOV/2] */
    float centroid_x_px;    /* Bright target X pixel centroid [0 .. width] */
    float centroid_y_px;    /* Bright target Y pixel centroid [0 .. height] */
    float avg_brightness;   /* Frame average intensity [0 .. 255] */
    bool  target_detected;  /* True if a bright target above threshold was found */
} camera_target_t;

/**
 * @brief Initialize the OV2640 camera on the Freenove ESP32-CAM board.
 *
 * @param jpeg_stream_mode If true, initializes in PIXFORMAT_JPEG for browser HTTP MJPEG streaming;
 *                         if false, initializes in PIXFORMAT_GRAYSCALE for on-board 2D centroid target tracking.
 * @return esp_err_t ESP_OK on success
 */
esp_err_t camera_driver_init(bool jpeg_stream_mode);

/**
 * @brief Start the HTTP MJPEG live video stream server on port 80 (URI "/").
 *
 * @return esp_err_t ESP_OK on success
 */
esp_err_t camera_driver_start_stream_server(void);

/**
 * @brief Capture one grayscale frame and compute the 2D (Yaw, Pitch) target reference angles.
 *
 * @param[out] out_target Populated with the detected target centroid and reference angles
 * @return esp_err_t ESP_OK on success
 */
esp_err_t camera_driver_get_target(camera_target_t *out_target);

#ifdef __cplusplus
}
#endif

#endif /* CAMERA_DRIVER_H */
