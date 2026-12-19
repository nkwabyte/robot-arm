/*
 * FEF-AI 4SD - ESP32-S3-CAM as a USB Video Class (UVC) webcam.
 *
 * Plugged into the Raspberry Pi 5 through the board's native USB ("USB"/OTG) port, the board shows up as a
 * normal webcam (/dev/videoN, MJPEG). The robot software opens it like any USB camera; see
 * docs/HARDWARE_BUILD.md §6 and §12.
 *
 * Based on Espressif's esp-iot-solution `usb_webcam` example (Apache-2.0), using the `usb_device_uvc` and
 * `esp32-camera` components. Changes: pin maps of the robot's boards with auto-detection at boot, PSRAM
 * fallback, sensor orientation from menuconfig, and a status log on the UART port.
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_camera.h"
#include "sdkconfig.h"
#include "usb_device_uvc.h"

static const char *TAG = "fef_cam";

/* bool Kconfig options are undefined (not 0) when switched off */
#ifdef CONFIG_FEF_CAM_VFLIP
#define CAM_VFLIP 1
#else
#define CAM_VFLIP 0
#endif
#ifdef CONFIG_FEF_CAM_HMIRROR
#define CAM_HMIRROR 1
#else
#define CAM_HMIRROR 0
#endif

/* Largest JPEG frame passed to USB. VGA at quality 12 is ~25-45 kB; SVGA ~40-60 kB. */
#define UVC_MAX_FRAME_BYTES (75 * 1024)

typedef struct {
    const char *name;
    int pwdn, reset, xclk, siod, sioc;
    int d[8];                                   /* D0..D7 = Y2..Y9 */
    int vsync, href, pclk;
} pinmap_t;

/* Order matters for auto-detect: the most likely board first. No map may use GPIO26-37 (flash / octal PSRAM). */
static const pinmap_t MAPS[] = {
#if CONFIG_FEF_CAM_PINMAP_AUTO || CONFIG_FEF_CAM_PINMAP_FREENOVE
    {"Freenove/GOOUUU ESP32-S3-CAM (ESP32-S3-EYE map)", -1, -1, 15, 4, 5,
     {11, 9, 8, 10, 12, 18, 17, 16}, 6, 7, 13},
#endif
#if CONFIG_FEF_CAM_PINMAP_AUTO || CONFIG_FEF_CAM_PINMAP_XIAO
    {"Seeed XIAO ESP32S3 Sense", -1, -1, 10, 40, 39,
     {15, 17, 18, 16, 14, 12, 11, 48}, 38, 47, 13},
#endif
#if CONFIG_FEF_CAM_PINMAP_CUSTOM
    {"custom (menuconfig)", CONFIG_FEF_CAM_PIN_PWDN, CONFIG_FEF_CAM_PIN_RESET, CONFIG_FEF_CAM_PIN_XCLK,
     CONFIG_FEF_CAM_PIN_SIOD, CONFIG_FEF_CAM_PIN_SIOC,
     {CONFIG_FEF_CAM_PIN_D0, CONFIG_FEF_CAM_PIN_D1, CONFIG_FEF_CAM_PIN_D2, CONFIG_FEF_CAM_PIN_D3,
      CONFIG_FEF_CAM_PIN_D4, CONFIG_FEF_CAM_PIN_D5, CONFIG_FEF_CAM_PIN_D6, CONFIG_FEF_CAM_PIN_D7},
     CONFIG_FEF_CAM_PIN_VSYNC, CONFIG_FEF_CAM_PIN_HREF, CONFIG_FEF_CAM_PIN_PCLK},
#endif
};
#define N_MAPS (sizeof(MAPS) / sizeof(MAPS[0]))

static const pinmap_t *s_map = NULL;            /* pin map whose sensor answered */
static bool s_psram = false;
static bool s_inited = false;
static framesize_t s_cur_size;
static int s_cur_quality;

static struct {
    camera_fb_t *cam;
    uvc_fb_t uvc;
} s_fb;

static esp_err_t camera_open(const pinmap_t *m, framesize_t size, int quality)
{
    if (s_inited && s_map == m && s_cur_size == size && s_cur_quality == quality) {
        return ESP_OK;
    }
    if (s_inited) {
        esp_camera_return_all();
        esp_camera_deinit();
        s_inited = false;
    }
    camera_config_t c = {
        .pin_pwdn = m->pwdn,
        .pin_reset = m->reset,
        .pin_xclk = m->xclk,
        .pin_sccb_sda = m->siod,
        .pin_sccb_scl = m->sioc,
        .pin_d0 = m->d[0], .pin_d1 = m->d[1], .pin_d2 = m->d[2], .pin_d3 = m->d[3],
        .pin_d4 = m->d[4], .pin_d5 = m->d[5], .pin_d6 = m->d[6], .pin_d7 = m->d[7],
        .pin_vsync = m->vsync,
        .pin_href = m->href,
        .pin_pclk = m->pclk,
        .xclk_freq_hz = CONFIG_FEF_CAM_XCLK_HZ,
        .ledc_timer = LEDC_TIMER_0,
        .ledc_channel = LEDC_CHANNEL_0,
        .pixel_format = PIXFORMAT_JPEG,
        .frame_size = size,
        .jpeg_quality = quality,
        /* 2 buffers in PSRAM keep the sensor capturing while USB sends; without PSRAM one buffer in DRAM */
        .fb_count = s_psram ? 2 : 1,
        .fb_location = s_psram ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM,
        .grab_mode = CAMERA_GRAB_WHEN_EMPTY,
    };
    esp_err_t err = esp_camera_init(&c);         /* cleans up after itself on failure */
    if (err != ESP_OK) {
        return err;
    }
    sensor_t *s = esp_camera_sensor_get();
    camera_sensor_info_t *info = esp_camera_sensor_get_info(&s->id);
    if (info == NULL || !info->support_jpeg) {
        ESP_LOGE(TAG, "sensor PID 0x%04x has no JPEG output - not usable as a UVC MJPEG camera", s->id.PID);
        esp_camera_deinit();
        return ESP_ERR_NOT_SUPPORTED;
    }
    if (s->id.PID == OV3660_PID) {               /* OV3660 comes up dark and over-saturated */
        s->set_brightness(s, 1);
        s->set_saturation(s, -2);
    }
    s->set_vflip(s, CAM_VFLIP);
    s->set_hmirror(s, CAM_HMIRROR);
    s_map = m;
    s_cur_size = size;
    s_cur_quality = quality;
    s_inited = true;
    return ESP_OK;
}

/* Find the pin map whose sensor answers on SCCB; leaves the camera running at 640x480. */
static bool camera_detect(void)
{
    for (size_t i = 0; i < N_MAPS; i++) {
        ESP_LOGI(TAG, "trying pin map: %s", MAPS[i].name);
        if (camera_open(&MAPS[i], FRAMESIZE_VGA, CONFIG_FEF_CAM_JPEG_QUALITY) == ESP_OK) {
            sensor_t *s = esp_camera_sensor_get();
            camera_sensor_info_t *info = esp_camera_sensor_get_info(&s->id);
            ESP_LOGI(TAG, "camera found: %s on \"%s\"", info ? info->name : "unknown sensor", MAPS[i].name);
            return true;
        }
    }
    return false;
}

static esp_err_t uvc_start_cb(uvc_format_t format, int width, int height, int rate, void *ctx)
{
    (void)ctx;
    ESP_LOGI(TAG, "host opened stream: %dx%d @ %d fps", width, height, rate);
    if (format != UVC_FORMAT_JPEG) {
        ESP_LOGE(TAG, "only MJPEG is supported");
        return ESP_ERR_NOT_SUPPORTED;
    }
    if (s_map == NULL) {
        ESP_LOGE(TAG, "no camera detected - check the ribbon cable and the pin map");
        return ESP_ERR_INVALID_STATE;
    }
    framesize_t size;
    int q = CONFIG_FEF_CAM_JPEG_QUALITY;
    if (width == 320 && height == 240) {
        size = FRAMESIZE_QVGA;
        q = q > 2 ? q - 2 : q;
    } else if (width == 480 && height == 320) {
        size = FRAMESIZE_HVGA;
        q = q > 2 ? q - 2 : q;
    } else if (width == 640 && height == 480) {
        size = FRAMESIZE_VGA;
    } else if (width == 800 && height == 600) {
        size = FRAMESIZE_SVGA;
        q += 2;
    } else {
        ESP_LOGE(TAG, "unsupported frame size %dx%d", width, height);
        return ESP_ERR_NOT_SUPPORTED;
    }
    if (!s_psram && size > FRAMESIZE_VGA) {
        ESP_LOGW(TAG, "no PSRAM: %dx%d may not fit in internal RAM", width, height);
    }
    esp_err_t err = camera_open(s_map, size, q);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "camera start failed: %s", esp_err_to_name(err));
    }
    return err;
}

static void uvc_stop_cb(void *ctx)
{
    (void)ctx;
    ESP_LOGI(TAG, "host closed stream");
}

static uvc_fb_t *uvc_fb_get_cb(void *ctx)
{
    (void)ctx;
    s_fb.cam = esp_camera_fb_get();
    if (s_fb.cam == NULL) {
        return NULL;
    }
    if (s_fb.cam->len > UVC_MAX_FRAME_BYTES) {   /* drop oversized frames instead of overflowing the USB buffer */
        ESP_LOGW(TAG, "frame %u B > %u B, dropped (raise JPEG quality number)",
                 (unsigned)s_fb.cam->len, (unsigned)UVC_MAX_FRAME_BYTES);
        esp_camera_fb_return(s_fb.cam);
        s_fb.cam = NULL;
        return NULL;
    }
    s_fb.uvc.buf = s_fb.cam->buf;
    s_fb.uvc.len = s_fb.cam->len;
    s_fb.uvc.width = s_fb.cam->width;
    s_fb.uvc.height = s_fb.cam->height;
    s_fb.uvc.format = UVC_FORMAT_JPEG;
    s_fb.uvc.timestamp = s_fb.cam->timestamp;
    return &s_fb.uvc;
}

static void uvc_fb_return_cb(uvc_fb_t *fb, void *ctx)
{
    (void)ctx;
    (void)fb;
    if (s_fb.cam != NULL) {
        esp_camera_fb_return(s_fb.cam);
        s_fb.cam = NULL;
    }
}

void app_main(void)
{
    s_psram = heap_caps_get_total_size(MALLOC_CAP_SPIRAM) > 0;
    ESP_LOGI(TAG, "FEF-AI 4SD UVC camera - PSRAM %s", s_psram ? "found" : "NOT found (single DRAM frame buffer)");

    bool cam_ok = camera_detect();
    if (!cam_ok) {
        ESP_LOGE(TAG, "no camera answered on any pin map. Check the ribbon cable (contacts facing the board, "
                      "latch closed) or select a custom pin map in menuconfig.");
    }

    uint8_t *uvc_buf = (uint8_t *)heap_caps_malloc(UVC_MAX_FRAME_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (uvc_buf == NULL) {
        ESP_LOGE(TAG, "cannot allocate the %u B USB buffer", (unsigned)UVC_MAX_FRAME_BYTES);
        return;
    }
    uvc_device_config_t cfg = {
        .uvc_buffer = uvc_buf,
        .uvc_buffer_size = UVC_MAX_FRAME_BYTES,
        .start_cb = uvc_start_cb,
        .fb_get_cb = uvc_fb_get_cb,
        .fb_return_cb = uvc_fb_return_cb,
        .stop_cb = uvc_stop_cb,
        .cb_ctx = NULL,
    };
    ESP_ERROR_CHECK(uvc_device_config(0, &cfg));
    ESP_ERROR_CHECK(uvc_device_init());
    ESP_LOGI(TAG, "USB webcam ready - connect the native USB port to the Pi");

    for (;;) {                                   /* periodic health line on the UART log */
        vTaskDelay(pdMS_TO_TICKS(10000));
        ESP_LOGI(TAG, "alive: camera %s, free internal %u B",
                 s_map ? "ok" : "MISSING", (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    }
}
