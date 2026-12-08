#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include "bsp/device.h"
#include "bsp/display.h"
#include "bsp/input.h"
#include "bsp/led.h"
#include "bsp/power.h"
#include "driver/gpio.h"
#include "esp_lcd_mipi_dsi.h"
#include "esp_lcd_panel_ops.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "hal/lcd_types.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "bmp_writer.h"
#include "camera_pipeline.h"
#include "yuv_convert.h"
#include "camera_sensor.h"
#include "catprinter.h"
#include "autoexposure.h"
#include "config.h"
#include "focus/autofocus.h"
#include "focus/focus_driver.h"
#include "fbdraw.h"
#include "photo.h"
#include "radio.h"
#include "icons.h"
#include "intfs.h"
#include "microphone.h"
#include "sdcard.h"
#include "splash.h"
#include "usb_device.h"
#include "video.h"
#include "viewer.h"

static char const TAG[] = "main";

// How long an HDMI bridge may go without delivering a frame before we
// tear the pipeline down and bring it back up, and how long to wait
// before trying that again. Four seconds is chosen to sit above the
// time a source needs to read our EDID and start sending TMDS after
// set_stream() raises HPD, which is comfortably over a second; a
// shorter trigger would interrupt a link that was about to come up.
// Width of the preview area with the HUD strip visible. The strip
// takes the remaining 200 px of the 800 px panel.
#define PREVIEW_AREA_W_WINDOWED 600u

#define NO_FRAME_REBUILD_MS   4000u
#define NO_FRAME_COOLDOWN_MS  5000u

#define DCIM_PATH "/sd/DCIM"

// Cap the sensor at 15 fps. At the native 50 fps the CSI DMA alone
// moves ~20 MB/s through PSRAM (10% of its total bandwidth) for frames
// we'd mostly throw away, and Step 7's H.264 recording target is also
// 15 fps — keeping the sensor locked to that rate means no frame
// dropping, no phase beating, and no wasted DMA.
#define PREVIEW_TARGET_FPS 15u

// Source descriptors for the OV5647 PHOTO ↔ VIDEO transitions. PHOTO
// uses the sensor's highest-res MIPI mode so preview and still capture
// can share a single WYSIWYG frame. VIDEO drops to 800x640 RAW8 so
// the PPA has enough headroom to do both the preview scale AND the
// YUV420 recording scale inside a 15 fps frame budget (1920x1080
// blew past ~83 ms per PPA op, turning the whole pipeline into a
// 6-fps slideshow). See camera.md §9 for the bandwidth math.
//
// OV5640/OV5645 use a single shared RGB565 source for all modes
// (built dynamically below from the active esp_cam_sensor_format_t)
// so the PHOTO↔VIDEO transition is a no-op for those sensors.
static const camera_source_t SRC_OV5647_PHOTO = {
    .width          = 1920,
    .height         = 1080,
    .input_format   = CAMERA_INPUT_RAW10,
    .lane_rate_mbps = 500,
};
static const camera_source_t SRC_OV5647_VIDEO = {
    .width          = 800,
    .height         = 640,
    .input_format   = CAMERA_INPUT_RAW8,
    .lane_rate_mbps = 200,
};

// Build a camera_source_t from the format the sensor driver just
// reported back via set_format_*. Used for OV5640/OV5645 where the
// dimensions and lane rate live entirely on the format struct so
// there's nothing to hardcode.
// Defined below with the rest of the runtime state; pick_source needs
// it to honour the saved HDMI colour-path choice.
static camera_config_t g_cfg;

static camera_source_t source_from_format(const esp_cam_sensor_format_t *fmt,
                                          camera_input_format_t input_format) {
    camera_source_t src = {
        .width          = fmt->width,
        .height         = fmt->height,
        .input_format   = input_format,
        // mipi_clk in the format struct is the per-lane bit rate in
        // Hz; the CSI controller config wants the same value in Mbps.
        .lane_rate_mbps = fmt->mipi_info.mipi_clk / 1000000u,
    };
    return src;
}

// Pick the camera_source_t matching (sensor_kind, mode). For the
// OV5647 we return the static SRC_* descriptors; for everything else
// we synthesise it from the format the driver just bound to.
// Caller must have run camera_sensor_set_format_*() immediately
// before so `fmt` reflects the active format.
static camera_source_t pick_source(camera_sensor_kind_t kind,
                                   bool is_video_mode,
                                   const esp_cam_sensor_format_t *fmt) {
    switch (kind) {
        case CAMERA_SENSOR_OV5647:
            return is_video_mode ? SRC_OV5647_VIDEO : SRC_OV5647_PHOTO;
        case CAMERA_SENSOR_OV9281:
            // Monochrome RAW10 — reuse the RAW10 demosaic path. The
            // P4 ISP will produce roughly grayscale RGB565 because
            // every input pixel carries the same luminance value
            // regardless of which Bayer position the demosaicer
            // assumes, with mild interpolation artifacts at edges.
            return source_from_format(fmt, CAMERA_INPUT_RAW10);
        case CAMERA_SENSOR_TC358743: {
            // HDMI bridge: packed YUV422, ISP in bypass, unpacked on
            // the CPU before the PPA sees it. Which target it unpacks
            // to is a saved setting, because the cheap one needs PPA
            // YUV420-input, which nothing here has ever exercised.
            camera_source_t src = source_from_format(fmt, CAMERA_INPUT_YUV422);
            src.yuv_path = (g_cfg.hdmi_color_path == HDMI_COLOR_PATH_RGB565)
                               ? CAMERA_YUV_PATH_RGB565
                               : CAMERA_YUV_PATH_YUV420;
            return src;
        }
        case CAMERA_SENSOR_DUMMY:
            // No sensor was found and the pipeline generates its own
            // frames. Dimensions still come from the format so there
            // is exactly one place that decides them; lane_rate_mbps
            // stays 0 because there is no MIPI link.
            return source_from_format(fmt, CAMERA_INPUT_TEST);
        case CAMERA_SENSOR_OV5640:
        case CAMERA_SENSOR_OV5645:
        default:
            // YUV-class sensors deliver RGB565. Unknown sensors fall
            // through here too — if the detect loop bound to something
            // we don't recognise we assume RGB565 input rather than
            // RAW Bayer because the ISP-bypass path is the safer
            // default (no chance of demosaicing non-Bayer data into
            // garbage).
            return source_from_format(fmt, CAMERA_INPUT_RGB565);
    }
}

typedef enum {
    MODE_PHOTO = 0,
    MODE_VIDEO,
    MODE_VIEW,
    MODE_CONFIG,
} app_mode_t;

static const char *mode_name(app_mode_t m) {
    switch (m) {
        case MODE_PHOTO:  return "PHOTO";
        case MODE_VIDEO:  return "VIDEO";
        case MODE_VIEW:   return "VIEW";
        case MODE_CONFIG: return "CONFIG";
    }
    return "?";
}

// Focus subsystem runtime state. Position is session-only — each boot
// starts at mid-range so the user isn't fighting whatever the previous
// session left the VCM at (e.g. after a lens swap). The driver itself
// (real chip vs. simulator vs. off) is selected via the config menu;
// see focus_driver.h.
static camera_config_t g_cfg           = {0};   // forward-declared above pick_source
// The detected sensor, published so the config menu can act on the
// Auto Exp toggle. Owned by app_main; NULL until detection succeeds.
static camera_sensor_t *g_sensor       = NULL;
static bool            g_focus_present = false;  // active driver probed OK
static uint16_t        g_focus_pos     = 512;
static int             g_focus_dir     = 0;      // -1, 0, +1
static int64_t         g_focus_last_us = 0;

// Exposure / brightness runtime state. g_bright_manual distinguishes
// "we are driving the exposure registers" from "the sensor's own AE
// loop is" — the OV9281 has no AE loop, so it is always manual there,
// while on the 5MP parts we leave the on-chip loop alone until the
// user actually presses Q or A. That way adding this control cannot
// regress the sensor paths that already work.
static bool              g_bright_manual = false;
static int               g_bright_step   = CAMERA_BRIGHT_DEFAULT;
static camera_exposure_t g_bright_now    = {0};
// Q/A repeat while held, and every press would otherwise rewrite
// /sd/camera.cfg. Coalesce into one write once the value has been
// still for a moment.
static int64_t           g_bright_save_at = 0;
#define BRIGHT_SAVE_DELAY_US  1500000

_Static_assert(CAMERA_BRIGHT_MAX == CONFIG_CAM_BRIGHTNESS_MAX &&
               CAMERA_BRIGHT_MIN == CONFIG_CAM_BRIGHTNESS_MIN,
               "config.h brightness range must match camera_sensor.h");

// Geometry and mode the preview pipeline is currently running with.
// Tracked at module scope so the config menu can rebuild the pipeline
// without needing app_main's locals in scope.
static bool     g_last_video_mode = false;
static uint32_t g_preview_area_w  = 0;
static uint32_t g_preview_area_h  = 0;

static esp_err_t switch_pipeline_to_source(camera_sensor_t *sensor,
                                           bool is_video_mode,
                                           uint32_t preview_area_w,
                                           uint32_t preview_area_h);

// Defined below with the rest of the exposure plumbing; the config menu
// needs them to apply the Auto Exp toggle immediately.
static void apply_brightness(camera_sensor_t *sensor);
static bool enter_auto_exposure(camera_sensor_t *sensor);
static void enter_manual_exposure(camera_sensor_t *sensor);
// True when there is any automatic exposure to switch to at all — an
// on-chip loop, or ours over the ISP statistics.
static bool auto_exposure_possible(camera_sensor_t *sensor);

// Defined below with the rest of the exposure plumbing; the config
// menu needs it to apply the Soft AE toggle immediately.
static void apply_brightness(camera_sensor_t *sensor);

// Config menu items. Tagged struct so a single table can hold boolean
// checkboxes, a string-cycler for the focus driver name, bounded
// integer cyclers (e.g. mic gain), and an enum cycler for the
// microphone type.
typedef enum {
    CFG_KIND_BOOL,
    CFG_KIND_DRIVER,
    CFG_KIND_INT,
    CFG_KIND_MIC_TYPE,
    CFG_KIND_HDMI_PATH,
} cfg_kind_t;

typedef struct {
    const char *label;
    cfg_kind_t  kind;
    void       *target;  // bool* (BOOL) / char[] (DRIVER) / int* (INT)
    int         imin;    // CFG_KIND_INT only — inclusive lower bound
    int         imax;    // CFG_KIND_INT only — inclusive upper bound
} cfg_item_t;

static cfg_item_t g_cfg_items[] = {
    { "Driver",     CFG_KIND_DRIVER, g_cfg.focus_driver,       0, 0 },
    { "Focus",      CFG_KIND_BOOL,   &g_cfg.focus_enabled,     0, 0 },
    { "Autofocus",  CFG_KIND_BOOL,   &g_cfg.autofocus_enabled, 0, 0 },
    { "Rotate 180", CFG_KIND_BOOL,   &g_cfg.rotate_180,        0, 0 },
    { "Auto Exp",   CFG_KIND_BOOL,   &g_cfg.auto_exposure,     0, 0 },
    { "Exp Step",   CFG_KIND_INT,    &g_cfg.cam_brightness,
                    CONFIG_CAM_BRIGHTNESS_MIN, CONFIG_CAM_BRIGHTNESS_MAX },
    { "Microphone", CFG_KIND_MIC_TYPE, &g_cfg.mic_type,        0, 0 },
    { "Mic Gain",   CFG_KIND_INT,    &g_cfg.mic_gain,
                    CONFIG_MIC_GAIN_MIN, CONFIG_MIC_GAIN_MAX },
    // HDMI bridge support. The probe row is the dangerous one and is
    // drawn in red; the other two only mean anything once a bridge has
    // actually been found, and are greyed out until then.
    { "HDMI Probe", CFG_KIND_BOOL,   &g_cfg.hdmi_probe,        0, 0 },
    { "HDMI Color", CFG_KIND_HDMI_PATH, &g_cfg.hdmi_color_path, 0, 0 },
    { "HDMI Bytes", CFG_KIND_INT,    &g_cfg.hdmi_yuv_order,
                    CONFIG_HDMI_YUV_ORDER_MIN, CONFIG_HDMI_YUV_ORDER_MAX },
    // The WiFi/Bluetooth stack, needed only by the BLE thermal printer.
    // Off means genuinely absent: nothing is initialised, so it costs no
    // internal SRAM, no SDIO traffic and no boot time. Toggling it
    // restarts the app -- see cfg_change_restarts().
    { "Radio",      CFG_KIND_BOOL,   &g_cfg.radio_enabled,     0, 0 },
    { "BLE Scan",   CFG_KIND_BOOL,   &g_cfg.radio_scan,        0, 0 },
};
#define CFG_ITEM_COUNT ((int)(sizeof(g_cfg_items) / sizeof(g_cfg_items[0])))
static int g_cfg_sel = 0;

// Item is selectable / can be toggled? Autofocus is greyed out unless
// a focus driver is currently active (Focus on + chip probed OK).
static bool cfg_item_enabled(const cfg_item_t *it) {
    if (it->target == &g_cfg.autofocus_enabled) return g_focus_present;
    // No automatic exposure to offer if the sensor has no AE loop and
    // the pipeline gives us no luminance statistics to build one from.
    if (it->target == &g_cfg.auto_exposure)  return auto_exposure_possible(g_sensor);
    // The manual step does nothing while automatic is driving, and
    // nothing at all on a sensor with no exposure registers to write.
    if (it->target == &g_cfg.cam_brightness) {
        return camera_sensor_has_manual_exposure(g_sensor) && !g_cfg.auto_exposure;
    }
    // The two HDMI tuning rows describe how to decode a bridge's
    // output. With no bridge attached there is nothing to decode, and
    // offering the knobs would suggest otherwise.
    if (it->target == &g_cfg.hdmi_color_path ||
        it->target == &g_cfg.hdmi_yuv_order) {
        return g_sensor && g_sensor->kind == CAMERA_SENSOR_TC358743;
    }
    // Nothing to scan with while the stack is not being brought up.
    if (it->target == &g_cfg.radio_scan) return g_cfg.radio_enabled;
    return true;
}

typedef enum {
    CFG_ACT_NOOP,           // disabled row, nothing happened
    CFG_ACT_CHANGED,        // value changed; please save
    CFG_ACT_PROBE_FAILED,   // driver probe rejected; show banner
} cfg_act_result_t;

// RETURN/SPACE on a config row. Bool rows toggle, the driver row
// cycles to the next entry in focus_driver_registry[].
static cfg_act_result_t cfg_item_activate(int idx) {
    cfg_item_t *it = &g_cfg_items[idx];
    if (!cfg_item_enabled(it)) return CFG_ACT_NOOP;

    if (it->kind == CFG_KIND_DRIVER) {
        char *target = (char *)it->target;
        const focus_driver_t *cur = focus_driver_by_name(target);
        int n = focus_driver_count();
        int cur_idx = -1;
        for (int i = 0; i < n; i++) {
            if (focus_driver_by_index(i) == cur) { cur_idx = i; break; }
        }
        const focus_driver_t *next = focus_driver_by_index((cur_idx + 1) % n);

        // Cycling the driver always force-disables Focus + Autofocus
        // so the user has to explicitly opt in to the new chip. This
        // sidesteps the messy "what if the new driver fails to probe
        // mid-swap" path entirely — toggling Focus back on does a
        // clean probe and a clear banner if the new driver isn't
        // there.
        if (g_cfg.focus_enabled || g_focus_present) {
            focus_select("");
            g_cfg.focus_enabled     = false;
            g_focus_present         = false;
            g_focus_dir             = 0;
            g_cfg.autofocus_enabled = false;
            autofocus_set_enabled(false);
        }
        strncpy(target, next->name, CONFIG_FOCUS_DRIVER_MAXLEN - 1);
        target[CONFIG_FOCUS_DRIVER_MAXLEN - 1] = '\0';
        return CFG_ACT_CHANGED;
    }

    if (it->kind == CFG_KIND_MIC_TYPE) {
        mic_type_t *mt   = (mic_type_t *)it->target;
        mic_type_t  prev = *mt;
        // Cycle: NONE → INMP441 → ICS43434 → NONE
        switch (prev) {
            case MIC_TYPE_NONE:     *mt = MIC_TYPE_INMP441;  break;
            case MIC_TYPE_INMP441:  *mt = MIC_TYPE_ICS43434; break;
            case MIC_TYPE_ICS43434:
            default:                *mt = MIC_TYPE_NONE;     break;
        }
        return (*mt != prev) ? CFG_ACT_CHANGED : CFG_ACT_NOOP;
    }

    if (it->kind == CFG_KIND_HDMI_PATH) {
        hdmi_color_path_t *hp   = (hdmi_color_path_t *)it->target;
        hdmi_color_path_t  prev = *hp;
        *hp = (prev == HDMI_COLOR_PATH_YUV420) ? HDMI_COLOR_PATH_RGB565
                                               : HDMI_COLOR_PATH_YUV420;
        // Changing this changes both the staging buffer's size and the
        // colour mode the PPA reads it as, so the pipeline has to come
        // back up rather than just picking up a new value.
        if (g_sensor) {
            esp_err_t err = switch_pipeline_to_source(g_sensor, g_last_video_mode,
                                                      g_preview_area_w, g_preview_area_h);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "hdmi_color_path switch failed: %d", err);
                *hp = prev;
                return CFG_ACT_NOOP;
            }
        }
        return CFG_ACT_CHANGED;
    }

    if (it->kind == CFG_KIND_INT) {
        int *iv   = (int *)it->target;
        int  prev = *iv;
        int  next = prev + 1;
        if (next > it->imax) next = it->imin;  // wrap
        *iv = next;
        if (iv == &g_cfg.mic_gain) {
            microphone_set_gain(*iv);
        } else if (iv == &g_cfg.hdmi_yuv_order) {
            // Read per frame by the conversion, so this takes effect
            // on the very next one with no rebuild.
            camera_pipeline_set_yuv_order(*iv);
        } else if (iv == &g_cfg.cam_brightness && g_sensor) {
            g_bright_step = *iv;
            apply_brightness(g_sensor);
        }
        return (*iv != prev) ? CFG_ACT_CHANGED : CFG_ACT_NOOP;
    }

    // CFG_KIND_BOOL
    bool *v    = (bool *)it->target;
    bool  prev = *v;
    *v         = !prev;

    if (v == &g_cfg.focus_enabled) {
        if (*v) {
            if (focus_select(g_cfg.focus_driver) == ESP_OK) {
                g_focus_pos     = focus_active()->pos_default;
                g_focus_present = true;
            } else {
                *v = false;  // revert
                return CFG_ACT_PROBE_FAILED;
            }
        } else {
            focus_select("");
            g_focus_present         = false;
            g_focus_dir             = 0;
            // Force autofocus off too — keeps persisted state consistent.
            g_cfg.autofocus_enabled = false;
            autofocus_set_enabled(false);
        }
    } else if (v == &g_cfg.autofocus_enabled) {
        autofocus_set_enabled(g_focus_present && *v);
    } else if (v == &g_cfg.rotate_180) {
        camera_pipeline_set_rotate_180(*v);
    } else if (v == &g_cfg.auto_exposure) {
        if (!g_sensor) {
            *v = prev;
            return CFG_ACT_NOOP;
        }
        if (*v) {
            if (!enter_auto_exposure(g_sensor)) {
                *v = prev;  // nothing to hand over to
                return CFG_ACT_NOOP;
            }
        } else {
            // Seed the manual step from whatever automatic had settled
            // on, so switching modes holds the picture rather than
            // jumping to a stored step from another lighting situation.
            enter_manual_exposure(g_sensor);
            apply_brightness(g_sensor);
            g_cfg.cam_brightness = g_bright_step;
        }
    }

    return (*v != prev) ? CFG_ACT_CHANGED : CFG_ACT_NOOP;
}

// Message to flash after a successful change, or NULL for the usual
// silent save.
//
// Only the two boot-time rows need one, and both of them get their
// effect from cfg_change_restarts() below rather than from the hint
// alone. The hint exists so the restart is announced rather than
// simply happening.
static const char *cfg_change_hint(int idx) {
    const cfg_item_t *it = &g_cfg_items[idx];
    if (it->target == &g_cfg.hdmi_probe) {
        return g_cfg.hdmi_probe ? "Probe on - restarting..."
                                : "Probe off - restarting...";
    }
    if (it->target == &g_cfg.radio_enabled) {
        return g_cfg.radio_enabled ? "Radio on - restarting..."
                                   : "Radio off - restarting...";
    }
    if (it->target == &g_cfg.radio_scan) {
        return g_cfg.radio_scan ? "Scan on - restarting..."
                                : "Scan off - restarting...";
    }
    return NULL;
}

// Whether to draw any printer UI at all. With the radio off there is no
// stack to find a printer with, so a permanently dead "Printer: none"
// row and a P key that can only ever say "not connected" would be pure
// noise. This is what keeps the default build looking exactly as it did
// before the printer existed.
static bool printer_ui_enabled(void) { return g_cfg.radio_enabled; }

// Rows whose value is only ever read during boot, so changing one does
// nothing at all until the next one.
//
// Sensor detection runs once, before the pipeline exists, so the HDMI
// probe cannot be re-run in place. The radio stack is deliberately the
// same: bringing it up once at boot and never tearing it down means no
// deinit path has to exist, and the NimBLE and esp-hosted teardown
// paths are exactly the ones worth not writing. Restarting is the
// cheaper correctness.
static bool cfg_change_restarts(int idx) {
    const cfg_item_t *it = &g_cfg_items[idx];
    return it->target == &g_cfg.hdmi_probe ||
           it->target == &g_cfg.radio_enabled ||
           it->target == &g_cfg.radio_scan;
}

// Restart back into this app rather than into the launcher.
//
// bsp_device_restart_to_launcher() works by zeroing the magic value the
// launcher left in RTC retain memory, which invalidates the appfs boot
// struct the bootloader consults; the bootloader then falls back to the
// launcher. Leaving that magic intact and simply resetting should bring
// us back up here, since RTC retain memory survives a soft reset.
static void restart_into_app(void) {
    viewer_close();
    ESP_LOGI(TAG, "restarting to apply a boot-time setting");
    esp_restart();
}

static size_t                       display_h_res        = 0;
static size_t                       display_v_res        = 0;
static bsp_display_color_format_t   display_color_format = BSP_DISPLAY_COLOR_FORMAT_16_565RGB;
static bsp_display_endianness_t     display_data_endian  = BSP_DISPLAY_ENDIAN_LITTLE;
static fbdraw_t                     fb                   = {0};
static QueueHandle_t                input_event_queue    = NULL;

// RGB565 colours used by this TU. FBDRAW_BLACK/WHITE are already defined
// in fbdraw.h; add the rest as short names for readability.
#define BLACK       FBDRAW_BLACK
#define WHITE       FBDRAW_WHITE
#define RED         FBDRAW_RED
#define YELLOW      fbdraw_rgb(255, 220, 0)
#define HUD_BG      fbdraw_rgb(32, 32, 32)    // dark grey strip behind HUD text
#define HUD_SEP     fbdraw_rgb(96, 96, 96)    // divider line in HUD
#define BANNER_BG   fbdraw_rgb(0, 0, 128)     // dark blue banner strip
#define MENU_HL_BG  fbdraw_rgb(64, 64, 0)     // dark yellow highlight in menu

// One-line printer state for the HUD. "none" covers both "the radio is up
// but nothing answered" and "we found something that was not a printer" --
// from the user's side those are the same situation. Paper status is shown
// because the driver already tracks it and running out mid-print is the
// failure people actually hit.
static const char *printer_status_line(void) {
    if (catprinter_is_busy())  return "Printer: sending";
    if (!catprinter_is_ready()) return "Printer: none";
    if (catprinter_paper_status() == CATPRINTER_PAPER_OUT) return "Printer: no paper";
    return "Printer: ready";
}

static uint16_t printer_status_colour(void) {
    if (catprinter_is_ready() &&
        catprinter_paper_status() == CATPRINTER_PAPER_OUT) {
        return RED;
    }
    return catprinter_is_ready() ? WHITE : HUD_SEP;
}

// Non-blocking display blit. We bypass bsp_display_blit() and manage
// the DMA-done semaphore ourselves so we can skip frames when the
// display is still busy transferring the previous one — no blocking,
// no tearing (double-buffered fb), and the camera pipeline is never
// stalled by display DMA.
static esp_lcd_panel_handle_t s_panel    = NULL;
static SemaphoreHandle_t      s_blit_done = NULL;

static IRAM_ATTR bool on_blit_done(esp_lcd_panel_handle_t panel,
                                   esp_lcd_dpi_panel_event_data_t *edata,
                                   void *user_ctx) {
    BaseType_t hpw = pdFALSE;
    xSemaphoreGiveFromISR(s_blit_done, &hpw);
    return hpw == pdTRUE;
}

// Blocking blit for one-shot screens (splash, errors) where we don't
// care about frame drops.
static void blit(void) {
    xSemaphoreTake(s_blit_done, pdMS_TO_TICKS(1000));
    esp_lcd_panel_draw_bitmap(s_panel, 0, 0,
                              display_h_res, display_v_res, fb.pixels);
}

static void splash(uint16_t bg, uint16_t fg, const char *line1, const char *line2) {
    fbdraw_clear(&fb, bg);
    fbdraw_hershey_string(&fb, fg, 16, 32, line1, 24);
    if (line2) {
        fbdraw_hershey_string(&fb, fg, 16, 64, line2, 18);
    }
    blit();
}

// Load the POSIX TZ string the launcher saved to NVS (namespace "system",
// key "tz") and apply it, so localtime_r() in photo.c produces wall-clock
// timestamps matching the timezone the user picked in tanmatsu-launcher's
// clock settings. Falls back to UTC if NVS has no entry.
static void apply_saved_timezone(void) {
    nvs_handle_t h;
    esp_err_t    err = nvs_open("system", NVS_READONLY, &h);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "no 'system' NVS namespace (%d), using UTC", err);
        setenv("TZ", "UTC0", 1);
        tzset();
        return;
    }
    char   tz[64] = {0};
    size_t tz_sz  = sizeof(tz);
    err = nvs_get_str(h, "tz", tz, &tz_sz);
    nvs_close(h);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "no 'tz' key in NVS (%d), using UTC", err);
        setenv("TZ", "UTC0", 1);
    } else {
        ESP_LOGI(TAG, "applying saved TZ=\"%s\"", tz);
        setenv("TZ", tz, 1);
    }
    tzset();
}

// Push the current brightness step at the sensor. Called after every
// set_format_*, because set_format replays the driver's whole init
// register table and that wipes the exposure/gain we wrote. A failure
// drops us back to whatever the sensor does on its own rather than
// leaving the HUD advertising a value that isn't actually programmed.
static void apply_brightness(camera_sensor_t *sensor) {
    if (autoexposure_is_enabled()) {
        // The software loop owns the registers; re-arm it with the
        // budget it had settled on rather than snapping back to a
        // ladder step it never chose.
        autoexposure_reapply(sensor);
        return;
    }
    if (!g_bright_manual) return;
    esp_err_t err = camera_sensor_set_brightness(sensor, g_bright_step, &g_bright_now);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "brightness step %d failed: %d", g_bright_step, err);
        g_bright_manual = false;
    }
}

// Is there any automatic exposure available to switch to? Either the
// sensor's own on-chip loop, or ours over the ISP luminance statistics
// (which exist only on a demosaicing pipeline).
static bool auto_exposure_possible(camera_sensor_t *sensor) {
    if (!sensor) return false;
    return camera_sensor_has_auto_exposure(sensor) || autoexposure_available();
}

// Hand exposure to whichever automatic this sensor has. Returns false
// if it has none, in which case nothing changed.
static bool enter_auto_exposure(camera_sensor_t *sensor) {
    if (!sensor) return false;
    if (camera_sensor_has_auto_exposure(sensor)) {
        if (camera_sensor_set_auto_exposure(sensor) != ESP_OK) return false;
        autoexposure_set_enabled(false);
        g_bright_manual = false;
        return true;
    }
    if (autoexposure_available()) {
        autoexposure_set_enabled(true);
        g_bright_manual = false;
        return true;
    }
    return false;
}

// Take exposure away from automatic, seeding the ladder from whatever
// it had converged to so the picture doesn't jump. The caller applies.
static void enter_manual_exposure(camera_sensor_t *sensor) {
    // Nothing to take over on a sensor with no exposure bank. Leaving
    // g_bright_manual false keeps apply_brightness() a no-op too.
    if (!camera_sensor_has_manual_exposure(sensor)) return;
    if (g_bright_manual) return;
    camera_exposure_t cur = {0};
    if (autoexposure_is_enabled()) {
        // Our own loop was driving: take its exact budget rather than
        // reading the registers back, then stand it down.
        cur.exposure_us = autoexposure_current_eg_us();
        cur.gain_q4     = 16;
        autoexposure_set_enabled(false);
    } else {
        // The sensor's on-chip loop was driving; read back what it
        // converged to.
        camera_sensor_read_exposure(sensor, &cur);
    }
    g_bright_step = (cur.exposure_us > 0)
                        ? camera_sensor_brightness_step_for(sensor, &cur)
                        : CAMERA_BRIGHT_DEFAULT;
    g_bright_manual = true;
}

// Q / A handler. The first press takes exposure away from whatever
// automatic was driving, seeded so the picture holds — the gesture
// reads as "lock the exposure, then trim it" the way it would on any
// real camera. Stepping below the bottom rung hands control back.
static void adjust_brightness(camera_sensor_t *sensor, int delta) {
    if (!camera_sensor_has_manual_exposure(sensor)) return;
    enter_manual_exposure(sensor);

    int next = g_bright_step + delta;
    if (next < CAMERA_BRIGHT_MIN) {
        if (enter_auto_exposure(sensor)) {
            g_cfg.auto_exposure = true;
            g_bright_save_at    = esp_timer_get_time() + BRIGHT_SAVE_DELAY_US;
            return;
        }
        next = CAMERA_BRIGHT_MIN;  // nothing to hand back to
    }
    if (next > CAMERA_BRIGHT_MAX) next = CAMERA_BRIGHT_MAX;

    g_bright_step = next;
    apply_brightness(sensor);
    if (g_bright_manual &&
        (g_cfg.cam_brightness != g_bright_step || g_cfg.auto_exposure)) {
        g_cfg.auto_exposure  = false;
        g_cfg.cam_brightness = g_bright_step;
        g_bright_save_at     = esp_timer_get_time() + BRIGHT_SAVE_DELAY_US;
    }
}

// Tear the current preview pipeline down, reconfigure the sensor to
// the format associated with the target mode, and bring the pipeline
// back up. Used on F1/F2/F3 transitions — PHOTO and VIEW share the
// preview format because F1 (viewer) doesn't actually stream from
// the camera, it just reuses the preview pipeline as a backdrop.
//
// On OV5647 the PHOTO and VIDEO modes use distinct sensor presets
// (high-res RAW10 vs low-res RAW8); on OV5640/OV5645 there is a
// single shared RGB565 format and the rebuild is technically
// unnecessary, but we still go through the motions so the pipeline
// state-machine has one path through every transition.
//
// Returns ESP_OK if the transition completes; on failure the pipeline
// is left torn down and the caller is expected to surface an error
// screen / banner to the user.
static esp_err_t switch_pipeline_to_source(camera_sensor_t *sensor,
                                           bool is_video_mode,
                                           uint32_t preview_area_w,
                                           uint32_t preview_area_h) {
    g_last_video_mode = is_video_mode;
    g_preview_area_w  = preview_area_w;
    g_preview_area_h  = preview_area_h;

    // Stop sensor stream first so the CSI DMA stops firing while we
    // tear down the controller.
    camera_sensor_stream(sensor, false);
    camera_preview_stop();

    // Reconfigure the sensor. On OV5647: PHOTO uses 1920x1080 RAW10
    // capped to PREVIEW_TARGET_FPS via VTS; VIDEO uses 800x640 RAW8
    // and leaves the native 50 fps alone (the video task only pulls
    // at 15 Hz, the extra frames are just wasted CSI DMA at <15 MB/s
    // which is free). On OV5640/OV5645: both modes pick the single
    // RGB565 preset and we cap to PREVIEW_TARGET_FPS unconditionally
    // (a no-op when the native rate is already <= 15).
    esp_cam_sensor_format_t fmt = {0};
    esp_err_t err;
    if (is_video_mode) {
        err = camera_sensor_set_format_video(sensor, &fmt);
        // OV5640/OV5645: the shared format runs at native 14/30 fps;
        // 30 fps is way over our PSRAM bandwidth budget, so apply the
        // cap on the video preset too. OV5647 keeps its native 50 fps
        // for VIDEO mode (see comment above), so only apply the cap
        // on RGB565-class sensors.
        if (err == ESP_OK && sensor->kind != CAMERA_SENSOR_OV5647) {
            if (camera_sensor_set_preview_fps(sensor, PREVIEW_TARGET_FPS) != ESP_OK) {
                ESP_LOGW(TAG, "fps cap on video preset failed");
            }
        }
    } else {
        err = camera_sensor_set_format_preview(sensor, &fmt);
        if (err == ESP_OK) {
            if (camera_sensor_set_preview_fps(sensor, PREVIEW_TARGET_FPS) != ESP_OK) {
                ESP_LOGW(TAG, "fps override failed, continuing at native rate");
            }
        }
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "sensor format switch: %d", err);
        return err;
    }

    // set_format replayed the driver's init table, so the exposure and
    // gain we had programmed are gone. Put them back before the stream
    // restarts, otherwise the first seconds of the new mode come up at
    // the driver's default brightness.
    apply_brightness(sensor);

    camera_source_t src = pick_source(sensor->kind, is_video_mode, &fmt);
    err = camera_preview_start(&src, preview_area_w, preview_area_h);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "preview start: %d", err);
        return err;
    }
    err = camera_sensor_stream(sensor, true);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "stream start: %d", err);
        camera_preview_stop();
        return err;
    }
    return ESP_OK;
}

// ---------------------------------------------------------------------
// TC358743 enable line (GPIO6)
//
// GPIO6 is camera-connector pin 5 -- the LED control line -- and is
// also wired to internal expansion pin E2. camera.md section 5 is
// explicit: "Do not configure GPIO6 unless your specific camera module
// actually has an LED and your application actually wants to control
// it." An HDMI bridge board repurposes that line as its own enable,
// which is why it has to be driven at all.
//
// It cannot be gated on having detected a bridge, because the bridge
// may need it high before it will answer on I2C. So instead: ordinary
// cameras are probed first with nothing touched, and only if that
// finds nothing -- and only if the user has explicitly opted in -- is
// the line examined and then driven.
// ---------------------------------------------------------------------
#define HDMI_ENABLE_GPIO 6

// Put GPIO6 back the way we found it. GPIO_MODE_DISABLE with both
// pulls off, NOT gpio_reset_pin(): that enables the internal pull-up,
// which is not the same as leaving the pin alone.
static void hdmi_enable_release(void) {
    gpio_config_t cfg = {
        .pin_bit_mask = BIT64(HDMI_ENABLE_GPIO),
        .mode         = GPIO_MODE_DISABLE,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&cfg);
}

// Is anything else driving GPIO6?
//
// Configure it as an input with the internal pull-up and read, then
// with the internal pull-down and read. The P4's internal pulls are
// weak -- tens of kilohms, so tens of microamps at 3V3 -- which is
// safe even into a hard short, and far too weak to override anything
// that is genuinely driving the net. If the pin follows the pull both
// ways, nothing else is on it and a push-pull output cannot contend.
// If it is stuck either way, something is driving it (or holding it
// with a strong external resistor) and we leave well alone.
static bool hdmi_enable_line_is_free(void) {
    gpio_config_t cfg = {
        .pin_bit_mask = BIT64(HDMI_ENABLE_GPIO),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    if (gpio_config(&cfg) != ESP_OK) return false;
    vTaskDelay(pdMS_TO_TICKS(2));
    const int with_pullup = gpio_get_level(HDMI_ENABLE_GPIO);

    cfg.pull_up_en   = GPIO_PULLUP_DISABLE;
    cfg.pull_down_en = GPIO_PULLDOWN_ENABLE;
    if (gpio_config(&cfg) != ESP_OK) return false;
    vTaskDelay(pdMS_TO_TICKS(2));
    const int with_pulldown = gpio_get_level(HDMI_ENABLE_GPIO);

    hdmi_enable_release();

    const bool floating = (with_pullup == 1 && with_pulldown == 0);
    if (!floating) {
        ESP_LOGW(TAG, "GPIO%d is held (pu=%d pd=%d) -- something else is "
                      "driving it; not asserting the HDMI enable",
                 HDMI_ENABLE_GPIO, with_pullup, with_pulldown);
    }
    return floating;
}

static bool hdmi_enable_assert(void) {
    if (!hdmi_enable_line_is_free()) return false;
    gpio_config_t cfg = {
        .pin_bit_mask = BIT64(HDMI_ENABLE_GPIO),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    if (gpio_config(&cfg) != ESP_OK) return false;
    gpio_set_level(HDMI_ENABLE_GPIO, 1);
    ESP_LOGW(TAG, "asserted GPIO%d (camera LED line / expansion pin E2) "
                  "as an HDMI bridge enable -- see camera.md section 5",
             HDMI_ENABLE_GPIO);
    vTaskDelay(pdMS_TO_TICKS(50));
    return true;
}

static void wait_for_esc(void) {
    while (1) {
        bsp_input_event_t event;
        if (xQueueReceive(input_event_queue, &event, portMAX_DELAY) == pdTRUE) {
            if (event.type == INPUT_EVENT_TYPE_NAVIGATION && event.args_navigation.state &&
                event.args_navigation.key == BSP_INPUT_NAVIGATION_KEY_ESC) {
                bsp_device_restart_to_launcher();
            }
        }
    }
}

void app_main(void) {
    // Switch the USB PHY out of badgelink mode back into flash/monitor mode.
    // Must run before bsp_device_initialize(). See videoplayer usb_device.c.
    usb_initialize();

    // ===== FOR DEVELOPMENT ONLY =====
    // Give the host-side serial monitor time to reconnect after the USB PHY
    // flip above — the Tanmatsu's monitor mode can take several seconds to
    // re-enumerate, and without this pause the first chunk of startup logs
    // is lost. Uncomment when you need to capture the very first boot logs.
    // vTaskDelay(pdMS_TO_TICKS(10000));
    // ===== END FOR DEVELOPMENT ONLY =====

    // Start the GPIO interrupt service
    gpio_install_isr_service(0);

    // Initialize the Non Volatile Storage partition
    esp_err_t res = nvs_flash_init();
    if (res == ESP_ERR_NVS_NO_FREE_PAGES || res == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        res = nvs_flash_erase();
        if (res != ESP_OK) {
            ESP_LOGE(TAG, "Failed to erase NVS flash: %d", res);
            return;
        }
        res = nvs_flash_init();
    }
    if (res != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize NVS flash: %d", res);
        return;
    }

    // The launcher stores the user's chosen timezone as a POSIX TZ string
    // in NVS. Apply it before any localtime_r() call so photo filenames
    // match wall-clock time.
    apply_saved_timezone();

    // Initialize the Board Support Package.
    // Display is configured as native RGB565 so the preview pipeline can
    // feed its PPA output straight into the framebuffer without any
    // software colour-space conversion. The ST7701 panel accepts RGB565
    // directly over MIPI DSI (COLMOD=0x55) so there is no penalty for
    // picking the lower bit depth here.
    const bsp_configuration_t bsp_configuration = {
        .display =
            {
                .requested_color_format = BSP_DISPLAY_COLOR_FORMAT_16_565RGB,
                .num_fbs                = 1,
            },
    };
    res = bsp_device_initialize(&bsp_configuration);
    if (res != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize BSP: %d", res);
        return;
    }

    // Get display parameters and rotation.
    res = bsp_display_get_parameters(&display_h_res, &display_v_res, &display_color_format, &display_data_endian);
    if (res != ESP_OK) {
        ESP_LOGE(TAG, "Failed to get display parameters: %d", res);
        return;
    }

    // Tanmatsu's ST7701 is a physical 480 x 800 portrait panel. The BSP
    // default orientation is BSP_DISPLAY_ROTATION_270 (landscape-right),
    // which fbdraw bakes into its user-coordinate transform. If the BSP
    // ever reports a different rotation or format we abort rather than
    // silently render wrong.
    if (display_color_format != BSP_DISPLAY_COLOR_FORMAT_16_565RGB) {
        ESP_LOGE(TAG, "fbdraw expects RGB565 (got %d)", display_color_format);
        return;
    }
    bsp_display_rotation_t display_rotation = bsp_display_get_default_rotation();
    if (display_rotation != BSP_DISPLAY_ROTATION_270) {
        ESP_LOGE(TAG, "fbdraw only supports ROT_270 (got %d)", display_rotation);
        return;
    }

    if (fbdraw_init(&fb, display_h_res, display_v_res) != ESP_OK) {
        ESP_LOGE(TAG, "fbdraw_init failed");
        return;
    }

    // Set up non-blocking display blit. Get the panel handle and
    // register our own DMA-completion callback, replacing the BSP's
    // default (which we no longer need since we call
    // esp_lcd_panel_draw_bitmap directly instead of bsp_display_blit).
    res = bsp_display_get_panel(&s_panel);
    if (res != ESP_OK) {
        ESP_LOGE(TAG, "bsp_display_get_panel: %d", res);
        return;
    }
    s_blit_done = xSemaphoreCreateBinary();
    xSemaphoreGive(s_blit_done);  // display starts idle
    esp_lcd_dpi_panel_event_callbacks_t blit_cbs = {
        .on_color_trans_done = on_blit_done,
    };
    res = esp_lcd_dpi_panel_register_event_callbacks(s_panel, &blit_cbs, NULL);
    if (res != ESP_OK) {
        ESP_LOGE(TAG, "register blit callbacks: %d", res);
        return;
    }

    // Get input event queue from BSP
    ESP_ERROR_CHECK(bsp_input_get_queue(&input_event_queue));

    // LEDs off
    for (int i = 0; i < 6; i++) {
        bsp_led_set_pixel(i, 0x000000);
    }
    bsp_led_send();
    bsp_led_set_mode(false);

    // Power on the camera (and, as a side effect, the C6 radio). The camera
    // enable line is shared with the C6 radio enable — see camera.md §3.
    splash(WHITE, BLACK, "Camera", "Enabling camera...");
    res = bsp_power_set_radio_state(BSP_POWER_RADIO_STATE_APPLICATION);
    if (res != ESP_OK) {
        ESP_LOGE(TAG, "Failed to assert camera/radio enable: %d", res);
        splash(RED, WHITE, "Camera error", "Cannot power camera");
        wait_for_esc();
        return;
    }

    // Mount the wear-levelled internal FAT partition (/int) — the
    // launcher stores HUD icons and other shared assets there. Failure
    // is non-fatal; icons_load() falls back to text labels.
    intfs_init();

    // Mount the SD card and create the DCIM folder.
    splash(WHITE, BLACK, "Camera", "Mounting SD card...");
    res = sdcard_init();
    if (res != ESP_OK) {
        ESP_LOGE(TAG, "Failed to mount SD card: %d", res);
        splash(RED, WHITE, "No SD card", "Insert an SD card and reboot");
        wait_for_esc();
        return;
    }

    if (mkdir(DCIM_PATH, 0777) != 0 && errno != EEXIST) {
        ESP_LOGE(TAG, "Failed to create %s: %s", DCIM_PATH, strerror(errno));
        splash(RED, WHITE, "SD error", "Cannot create /sd/DCIM");
        wait_for_esc();
        return;
    }
    ESP_LOGI(TAG, "%s ready", DCIM_PATH);

    // Load function-key icons. Both /sd and /int are now mounted, so
    // the ESC override under /sd/apps/at.cavac.tanmatype/ wins over
    // the launcher default at /int/icons/. Best effort — missing PNGs
    // are tolerated and the HUD draws "F1" / "Esc" text instead.
    icons_load();

    // Load /sd/camera.cfg. Missing file is non-fatal — config_load
    // seeds defaults and writes a template for the user. If the focus
    // subsystem is enabled, activate the configured driver now so we
    // can (a) apply the mid-range starting position and (b) warn via
    // banner if the module isn't actually attached.
    config_load(&g_cfg);
    // First of three heap samples. The app has never had any heap
    // instrumentation, and phase 3 turns on what is by far its largest
    // consumer of internal SRAM, so "what was free before" has to be a
    // measured number rather than an assumption.
    radio_log_heap("boot");
    camera_pipeline_set_rotate_180(g_cfg.rotate_180);
    microphone_set_gain(g_cfg.mic_gain);
    camera_pipeline_set_yuv_order(g_cfg.hdmi_yuv_order);
    bool show_focus_missing_banner = false;
    bool show_no_camera_banner      = false;
    if (g_cfg.focus_enabled) {
        if (focus_select(g_cfg.focus_driver) == ESP_OK) {
            g_focus_pos     = focus_active()->pos_default;
            g_focus_present = true;
            ESP_LOGI(TAG, "focus driver '%s' ready, pos=%u",
                     focus_active_name(), g_focus_pos);
        } else {
            ESP_LOGW(TAG, "focus driver '%s' enabled in config but not detected",
                     g_cfg.focus_driver);
            show_focus_missing_banner = true;
        }
    }

    // Show the branded splash screen for 2 seconds (non-fatal if missing).
    splash_show(&fb);

    // Detect the camera sensor and configure it for the preview format.
    // The JPEG splash screen stays visible during detection. The detect
    // loop walks every linker-registered esp_cam_sensor driver, so any
    // of OV5647/OV5640/OV5645 will bind here depending on what's
    // physically wired to the I2C bus.
    camera_sensor_t sensor = {0};
    if (camera_sensor_detect_scoped(&sensor, CAMERA_DETECT_ORDINARY) != ESP_OK) {
        // Nothing ordinary answered. Only now, and only with explicit
        // consent, is it worth waking a possible HDMI bridge -- doing
        // so means driving a pin shared with an expansion header.
        bool found = false;
        if (g_cfg.hdmi_probe) {
            ESP_LOGW(TAG, "no camera found; hdmi_probe is set, trying the "
                          "HDMI bridge");
            if (hdmi_enable_assert()) {
                found = (camera_sensor_detect_scoped(&sensor, CAMERA_DETECT_BRIDGE)
                         == ESP_OK);
                if (!found) hdmi_enable_release();
            }
        }
        if (!found) {
            // Falling back rather than stopping. The old behaviour --
            // error splash, wait for ESC, exit -- made the settings
            // menu unreachable, and the settings menu is where the
            // HDMI bridge probe is switched on. A user with nothing
            // but a bridge attached could therefore never enable the
            // one thing that would have detected it.
            //
            // The test pattern is not disguised as a camera: the HUD
            // reports the sensor as DUMMY, and a banner says so at
            // startup.
            camera_sensor_attach_dummy(&sensor);
            show_no_camera_banner = true;
        }
    } else if (sensor.kind == CAMERA_SENSOR_TC358743) {
        // A bridge that answered without its enable line may still
        // need it to actually stream.
        hdmi_enable_assert();
    }
    g_sensor = &sensor;
    esp_cam_sensor_format_t initial_fmt = {0};
    if (camera_sensor_set_format_preview(&sensor, &initial_fmt) != ESP_OK) {
        splash(RED, WHITE, "Camera error", "Format not supported");
        wait_for_esc();
        return;
    }
    // set_format wrote the format's default VTS; override it to our
    // target rate before starting the stream. This has to happen
    // AFTER set_format (which would otherwise overwrite it) and can
    // happen BEFORE the CSI pipeline comes up (SCCB writes are
    // independent of the stream). On sensors whose native rate is
    // already <= PREVIEW_TARGET_FPS the override is a no-op.
    if (camera_sensor_set_preview_fps(&sensor, PREVIEW_TARGET_FPS) != ESP_OK) {
        ESP_LOGW(TAG, "Failed to lower preview fps, continuing at native rate");
    }

    // Exposure. Two different situations share one code path here:
    //
    //   - A sensor with no on-chip AE (OV9281) has to be driven
    //     manually or it stays at whatever single brightness its init
    //     table happens to produce, forever. Manual is not optional,
    //     so an unset config means "start at the default step".
    //   - A sensor with an on-chip AE loop (OV5647/OV5640/OV5645) is
    //     left alone unless the user has previously saved an explicit
    //     step, so existing installs behave exactly as before.
    //
    // This has to run after the fps override: capping to 15 fps
    // doubles VTS, and the exposure ceiling is derived from VTS.
    g_bright_step = g_cfg.cam_brightness;
    if (!camera_sensor_has_manual_exposure(&sensor)) {
        // No exposure bank to program. Skipping the branches below
        // also avoids apply_brightness() logging a failure for a
        // sensor that was never going to accept the write.
        g_bright_manual = false;
    } else if (g_cfg.auto_exposure && camera_sensor_has_auto_exposure(&sensor)) {
        // The sensor's own loop is already running and is what "auto"
        // means here. Touching the exposure registers would switch it
        // off, so don't.
        g_bright_manual = false;
    } else {
        // Everything else starts by programming a real exposure. That
        // includes the auto case on a sensor without an on-chip loop:
        // the software loop only starts once the ISP exists and needs a
        // second or two to converge, and the driver's init-table
        // default is what you would be staring at until then.
        g_bright_manual = true;
        apply_brightness(&sensor);
        if (g_cfg.auto_exposure) {
            // Arm the software loop; it picks the flag up when
            // camera_preview_start brings the ISP (and with it the AE
            // statistics block) into existence, and seeds itself from
            // the exposure just written above. If this pipeline turns
            // out to have no statistics block the loop simply never
            // runs and we stay on the step written above.
            g_bright_manual = false;
            autoexposure_set_enabled(true);
        }
    }
    // NOTE: set_format leaves the sensor stream OFF. We bring up the CSI
    // pipeline FIRST so the CSI PHY is listening before the sensor starts
    // transmitting frames — starting the sensor while nothing is listening
    // was making the CSI PHY fail to lock on subsequent frames.

    // Layout (user landscape, 800 x 480):
    //
    //   +---------------------------------+------------+
    //   |                                 |            |
    //   |            BLACK BAR            |            |
    //   |  +---------------------------+  |    HUD     |
    //   |  |                           |  |  (600,0)-  |
    //   |  |     16:9 camera feed      |  |  (799,479) |
    //   |  |      (600 x 337)          |  |            |
    //   |  +---------------------------+  |            |
    //   |            BLACK BAR            |            |
    //   +---------------------------------+------------+
    //
    // Sensor is 1920 x 1080 (16:9). Preview area is 600 x 480 (5:4),
    // so we letterbox: pick the largest PPA 1/16 scale that fits
    // 1920 x 1080 inside 600 x 480. That's 5/16 (= 0.3125 exact),
    // which gives 600 x 337.5 → 600 x 337 content in user view, with
    // (480-337)/2 = 71 pixels of black bar above and below.
    //
    // The HUD strip on the right stays the same: 200 px wide, full
    // height.
    const uint32_t logical_w       = fb.user_w;                  // 800
    const uint32_t logical_h       = fb.user_h;                  // 480

    // Not const: F5 gives the preview the whole panel and hides the
    // HUD. The derived values are recomputed from preview_area_w
    // rather than re-hardcoded, so there is exactly one place that
    // knows how wide the strip is.
    bool     fullscreen     = false;
    uint32_t preview_area_w = PREVIEW_AREA_W_WINDOWED;
    uint32_t preview_area_h = logical_h;                       // 480
    uint32_t hud_area_x     = preview_area_w;                  // 600
    uint32_t hud_area_w     = logical_w - preview_area_w;      // 200

    camera_source_t initial_src = pick_source(sensor.kind, false, &initial_fmt);
    g_last_video_mode = false;
    g_preview_area_w  = preview_area_w;
    g_preview_area_h  = preview_area_h;
    if (camera_preview_start(&initial_src, preview_area_w, preview_area_h) != ESP_OK) {
        splash(RED, WHITE, "Camera error", "Pipeline start failed");
        wait_for_esc();
        return;
    }

    // Now that the CSI PHY, ISP and DMA are all primed and waiting,
    // actually tell the sensor to start streaming.
    if (camera_sensor_stream(&sensor, true) != ESP_OK) {
        splash(RED, WHITE, "Camera error", "Stream start failed");
        wait_for_esc();
        return;
    }
    radio_log_heap("camera up");

    // The radio comes up last, and deliberately so. The PR brings it up
    // in app_main before the camera and splashes fatally if it fails,
    // which turns a printer problem into a camera that will not boot.
    // Here the camera already has everything it asked for, and a radio
    // that does not come up costs exactly the printer.
    if (g_cfg.radio_enabled) {
        splash(WHITE, BLACK, "Camera", "Starting radio...");
        esp_err_t rerr = radio_start(g_cfg.radio_scan);
        if (rerr != ESP_OK) {
            ESP_LOGW(TAG, "radio unavailable (%d); continuing without it", rerr);
        }
        radio_log_heap("radio up");
    }

    app_mode_t mode          = MODE_PHOTO;
    bool       space_pending = false;
    bool       print_pending = false;

    // Banner state for brief on-screen messages after a save.
    char       banner_text[64] = {0};
    TickType_t banner_until    = 0;
    // Non-zero once a boot-time setting has been changed: the tick at
    // which to reset. Deferred rather than immediate so the banner
    // saying so reaches the panel first.
    TickType_t restart_at      = 0;

    if (show_no_camera_banner) {
        // Longer than the focus banner and checked first: a green
        // screen with a bar sweeping across it is not self-explanatory,
        // and mistaking it for a broken camera would be an easy thing
        // to do.
        snprintf(banner_text, sizeof(banner_text), "No camera - test pattern");
        banner_until = xTaskGetTickCount() + pdMS_TO_TICKS(6000);
    } else if (show_focus_missing_banner) {
        snprintf(banner_text, sizeof(banner_text), "%s not detected",
                 g_cfg.focus_driver);
        banner_until = xTaskGetTickCount() + pdMS_TO_TICKS(3500);
    }

    // Apply autofocus enable to match the loaded config now that we
    // know whether the driver is actually present.
    autofocus_set_enabled(g_focus_present && g_cfg.autofocus_enabled);

    // Tracks which mode the user was in before opening the config
    // menu so F4/ESC returns them there. Only meaningful when
    // mode == MODE_CONFIG.
    app_mode_t prev_mode = MODE_PHOTO;

    // The preview blit lands in the middle of the preview area; the
    // letterbox bars and pillars around it are black and, for a given
    // sensor geometry, never change. Repainting them every frame is
    // four fills over the widest part of the screen for no visible
    // benefit, so instead we repaint only when something could have
    // disturbed them and count the repaint down across BOTH buffers —
    // one drawn frame per buffer, since every blit swaps.
    int      preview_bars_dirty = 2;
    uint32_t preview_bars_pw    = 0;  // geometry the bars were painted for
    uint32_t preview_bars_ph    = 0;

    // Stream-loss recovery for the HDMI bridge. Counted in units of
    // the 100 ms camera_preview_wait_frame() timeout.
    uint32_t no_frame_streak_ms       = 0;
    int64_t  stream_recovery_after_us = 0;

    // The mic runs whenever the user is in video mode (actual or
    // via the config menu entered from it) AND mic_type is set to
    // something other than NONE. We reconcile declaratively once per
    // loop iteration so any combination of mode change + config
    // toggle converges without each call-site needing its own
    // start/stop plumbing.
    #define MIC_SHOULD_RUN(m, pm) ( \
        g_cfg.mic_type != MIC_TYPE_NONE && \
        ((m) == MODE_VIDEO || ((m) == MODE_CONFIG && (pm) == MODE_VIDEO)))

    // Helper lambda-ish: a transient banner with a default 2.5s duration.
    #define SHOW_BANNER(fmt, ...) do { \
        snprintf(banner_text, sizeof(banner_text), fmt, ##__VA_ARGS__); \
        banner_until = xTaskGetTickCount() + pdMS_TO_TICKS(2500); \
    } while (0)

    while (1) {
        // Bring the mic state in line with the current mode + config
        // before any other per-frame work. Start/stop failures are
        // logged by microphone.c; we don't surface them here because
        // the mic is optional hardware — the user can unplug it and
        // we keep falling back to silent audio tracks.
        {
            bool want = MIC_SHOULD_RUN(mode, prev_mode);
            if (want && !microphone_is_running()) {
                microphone_start(g_cfg.mic_type);
            } else if (!want && microphone_is_running()) {
                microphone_stop();
            }
        }

        // Drain any queued input events. Mode switches apply immediately;
        // space is latched so capture runs AFTER the blit of the current
        // frame (so the user gets visual feedback that the shutter fired).
        bsp_input_event_t event;
        while (xQueueReceive(input_event_queue, &event, 0) == pdTRUE) {
            // UP/DOWN need both press and release so we can implement
            // hold-to-scan focus. Handle those first, before the
            // press-only switch below.
            if (event.type == INPUT_EVENT_TYPE_NAVIGATION &&
                (event.args_navigation.key == BSP_INPUT_NAVIGATION_KEY_UP ||
                 event.args_navigation.key == BSP_INPUT_NAVIGATION_KEY_DOWN)) {
                if (mode == MODE_CONFIG) {
                    if (event.args_navigation.state) {
                        if (event.args_navigation.key == BSP_INPUT_NAVIGATION_KEY_UP) {
                            g_cfg_sel = (g_cfg_sel - 1 + CFG_ITEM_COUNT) % CFG_ITEM_COUNT;
                        } else {
                            g_cfg_sel = (g_cfg_sel + 1) % CFG_ITEM_COUNT;
                        }
                    }
                } else if (g_focus_present && mode != MODE_VIEW) {
                    int dir = (event.args_navigation.key == BSP_INPUT_NAVIGATION_KEY_UP)
                                ? +1 : -1;
                    if (event.args_navigation.state) {
                        g_focus_dir     = dir;
                        g_focus_last_us = esp_timer_get_time();
                        if (g_cfg.autofocus_enabled) {
                            autofocus_set_manual_override(true);
                        }
                    } else if (g_focus_dir == dir) {
                        g_focus_dir = 0;
                        if (g_cfg.autofocus_enabled) {
                            autofocus_set_manual_override(false);
                        }
                    }
                }
                continue;
            }

            if (event.type == INPUT_EVENT_TYPE_NAVIGATION && event.args_navigation.state) {
                switch (event.args_navigation.key) {
                    case BSP_INPUT_NAVIGATION_KEY_ESC:
                        if (mode == MODE_CONFIG) {
                            mode = prev_mode;
                            break;
                        }
                        // Esc used to stop the recording and leave for
                        // the launcher in one press, which makes a
                        // brushed key cost you the take. Recording is
                        // ended deliberately, with SPACE, and only then
                        // does Esc mean what it usually means.
                        if (video_is_recording()) {
                            SHOW_BANNER("Recording — SPACE to stop first");
                            break;
                        }
                        viewer_close();
                        bsp_device_restart_to_launcher();
                        break;

                    case BSP_INPUT_NAVIGATION_KEY_F4:
                        if (video_is_recording()) break;
                        if (mode == MODE_CONFIG) {
                            mode = prev_mode;
                        } else {
                            prev_mode = mode;
                            mode      = MODE_CONFIG;
                            g_cfg_sel = 0;
                        }
                        break;

                    case BSP_INPUT_NAVIGATION_KEY_F5:
                        // Give the preview the whole panel and hide the
                        // HUD. Not while recording: the pipeline rebuild
                        // below would stop the muxer mid-file. Not in the
                        // viewer or the config menu either, where there
                        // is no preview to enlarge and the HUD is the
                        // interface.
                        // Recording would be stopped by the pipeline
                        // rebuild this eventually triggers. In the
                        // viewer and the config menu there is no
                        // preview to enlarge, and the toggle would
                        // look like it had done nothing.
                        if (video_is_recording()) break;
                        if (mode == MODE_VIEW || mode == MODE_CONFIG) break;
                        fullscreen = !fullscreen;
                        // Fullscreen hides the HUD, and with it the hint
                        // that would tell you how to leave — so the only
                        // moment to say it is on the way in. The banner
                        // is drawn outside the fullscreen conditional
                        // for exactly this reason.
                        if (fullscreen) SHOW_BANNER("F5 exits fullscreen");
                        break;

                    case BSP_INPUT_NAVIGATION_KEY_RETURN:
                        if (mode == MODE_CONFIG && CFG_ITEM_COUNT > 0) {
                            cfg_act_result_t r = cfg_item_activate(g_cfg_sel);
                            if (r == CFG_ACT_CHANGED) {
                                config_save(&g_cfg);
                                const char *hint = cfg_change_hint(g_cfg_sel);
                                if (hint) SHOW_BANNER("%s", hint);
                                if (cfg_change_restarts(g_cfg_sel)) {
                                    restart_at = xTaskGetTickCount() +
                                                 pdMS_TO_TICKS(1200);
                                }
                            } else if (r == CFG_ACT_PROBE_FAILED) {
                                SHOW_BANNER("%s not detected", g_cfg.focus_driver);
                            }
                        } else if (mode == MODE_VIDEO && !video_is_recording()) {
                            // Debug hook: dump 5 s of raw I2S samples
                            // to /sd/miccal.wav for offline analysis.
                            // The main loop is blocked during the
                            // dump — fine for a temporary diagnostic.
                            if (!microphone_is_running()) {
                                SHOW_BANNER("Enable mic in config first");
                            } else {
                                esp_err_t derr = microphone_debug_raw_dump(
                                    "/sd/miccal.wav", 5);
                                if (derr == ESP_OK) {
                                    SHOW_BANNER("Saved /sd/miccal.wav");
                                } else {
                                    SHOW_BANNER("Dump failed: %d", derr);
                                }
                            }
                        }
                        break;

                    case BSP_INPUT_NAVIGATION_KEY_F1:
                        if (video_is_recording()) break;  // stop recording first
                        if (mode != MODE_VIEW) {
                            // Entering view mode: scan DCIM and decode the
                            // newest image. The live preview keeps running
                            // in the background so we can bounce back to
                            // photo/video mode instantly.
                            // Viewer fits inside the preview area only — HUD
                            // keeps its right-hand strip in view mode too.
                            esp_err_t verr = viewer_open(DCIM_PATH, preview_area_w, preview_area_h);
                            if (verr == ESP_OK) {
                                mode = MODE_VIEW;
                            } else if (verr == ESP_ERR_NOT_FOUND) {
                                SHOW_BANNER("No photos in /sd/DCIM");
                            } else {
                                SHOW_BANNER("Viewer open failed (%d)", verr);
                            }
                        }
                        break;

                    case BSP_INPUT_NAVIGATION_KEY_F2:
                        if (video_is_recording()) break;  // finish recording first
                        if (mode == MODE_VIEW) viewer_close();
                        if (mode != MODE_PHOTO) {
                            // Coming back from VIDEO: re-bring the
                            // pipeline up on the preview format. On
                            // OV5647 that's the 1920x1080 RAW10 preset
                            // so subsequent photos are sharp; on
                            // OV5640/OV5645 it's the same shared RGB565
                            // format we were already on, so this is a
                            // pipeline rebuild but no sensor-side
                            // format change.
                            esp_err_t serr = switch_pipeline_to_source(
                                &sensor, false,
                                preview_area_w, preview_area_h);
                            if (serr != ESP_OK) {
                                SHOW_BANNER("Mode switch failed (%d)", serr);
                                break;
                            }
                        }
                        mode = MODE_PHOTO;
                        break;

                    case BSP_INPUT_NAVIGATION_KEY_F3:
                        if (video_is_recording()) break;  // already in video mode
                        if (mode == MODE_VIEW) viewer_close();
                        if (mode != MODE_VIDEO) {
                            // OV5647: swap to 800x640 RAW8 so the PPA
                            // has enough headroom for preview + YUV420
                            // recording scale inside 15 fps budget.
                            // OV5640/OV5645: same shared RGB565 format
                            // as PHOTO mode (those sensors don't have
                            // a separate low-res video preset).
                            esp_err_t serr = switch_pipeline_to_source(
                                &sensor, true,
                                preview_area_w, preview_area_h);
                            if (serr != ESP_OK) {
                                SHOW_BANNER("Mode switch failed (%d)", serr);
                                break;
                            }
                        }
                        mode = MODE_VIDEO;
                        break;

                    case BSP_INPUT_NAVIGATION_KEY_VOLUME_UP:
                    case BSP_INPUT_NAVIGATION_KEY_VOLUME_DOWN:
                        // Live mic-gain trim in video mode (preview +
                        // recording). Clamp to the configured range,
                        // push the new value into the mic task, and
                        // persist to /sd/camera.cfg so the next boot
                        // starts at the user's preferred level.
                        if (mode == MODE_VIDEO) {
                            int delta = (event.args_navigation.key ==
                                         BSP_INPUT_NAVIGATION_KEY_VOLUME_UP)
                                            ? +1 : -1;
                            int newg  = g_cfg.mic_gain + delta;
                            if (newg < CONFIG_MIC_GAIN_MIN) newg = CONFIG_MIC_GAIN_MIN;
                            if (newg > CONFIG_MIC_GAIN_MAX) newg = CONFIG_MIC_GAIN_MAX;
                            if (newg != g_cfg.mic_gain) {
                                g_cfg.mic_gain = newg;
                                microphone_set_gain(newg);
                                config_save(&g_cfg);
                            }
                        }
                        break;

                    case BSP_INPUT_NAVIGATION_KEY_LEFT:
                        if (mode == MODE_VIEW) {
                            // ◄ = newer. Ends at index 0.
                            viewer_prev();
                        }
                        break;

                    case BSP_INPUT_NAVIGATION_KEY_RIGHT:
                        if (mode == MODE_VIEW) {
                            // ► = older. Ends at last index.
                            viewer_next();
                        }
                        break;

                    default:
                        break;
                }
            }
            if (event.type == INPUT_EVENT_TYPE_KEYBOARD) {
                const char kc = (char)event.args_keyboard.ascii;
                if (kc == ' ') {
                    if (mode == MODE_CONFIG) {
                        if (CFG_ITEM_COUNT > 0) {
                            cfg_act_result_t r = cfg_item_activate(g_cfg_sel);
                            if (r == CFG_ACT_CHANGED) {
                                config_save(&g_cfg);
                                const char *hint = cfg_change_hint(g_cfg_sel);
                                if (hint) SHOW_BANNER("%s", hint);
                                if (cfg_change_restarts(g_cfg_sel)) {
                                    restart_at = xTaskGetTickCount() +
                                                 pdMS_TO_TICKS(1200);
                                }
                            } else if (r == CFG_ACT_PROBE_FAILED) {
                                SHOW_BANNER("%s not detected", g_cfg.focus_driver);
                            }
                        }
                    } else {
                        space_pending = true;
                    }
                } else if ((kc == 'p' || kc == 'P') && printer_ui_enabled() &&
                           (mode == MODE_PHOTO ||
                            (mode == MODE_VIEW && viewer_has_image()))) {
                    print_pending = true;
                } else if ((kc == 'q' || kc == 'Q' || kc == 'a' || kc == 'A') &&
                           (mode == MODE_PHOTO || mode == MODE_VIDEO)) {
                    // Q brighter / A darker. Live in both preview and
                    // recording — the exposure registers are written
                    // over SCCB while the sensor streams, which is the
                    // same thing an on-chip AE loop does every frame.
                    adjust_brightness(&sensor, (kc == 'q' || kc == 'Q') ? +1 : -1);
                }
            }
        }

        // Fullscreen only means anything where there is a preview to
        // enlarge. The viewer and the config menu always get the
        // windowed layout, so their HUD has somewhere to live —
        // otherwise entering the viewer from a fullscreen preview
        // strands you with no hints and no way back, since F5 is
        // rightly inert there.
        const bool layout_fullscreen =
            fullscreen && (mode == MODE_PHOTO || mode == MODE_VIDEO);
        const uint32_t want_area_w =
            layout_fullscreen ? logical_w : PREVIEW_AREA_W_WINDOWED;
        if (want_area_w != preview_area_w) {
            preview_area_w = want_area_w;
            hud_area_x     = preview_area_w;
            hud_area_w     = logical_w - preview_area_w;
            // The margins move and the HUD strip changes hands.
            preview_bars_dirty = 2;
        }

        // Rebuild only when the preview's target size has actually
        // changed AND something is going to draw it. That keeps F4 and
        // F1 as cheap as they have always been, and defers the cost of
        // an F5 pressed just before F1 until it is worth paying — which
        // matters most on the HDMI bridge, where every rebuild drops
        // HPD and costs seconds of renegotiation.
        if (mode != MODE_VIEW && mode != MODE_CONFIG &&
            preview_area_w != g_preview_area_w && !video_is_recording()) {
            esp_err_t ferr = switch_pipeline_to_source(&sensor, mode == MODE_VIDEO,
                                                       preview_area_w, preview_area_h);
            if (ferr != ESP_OK) {
                SHOW_BANNER("Fullscreen failed (%d)", ferr);
                fullscreen = false;
            }
            preview_bars_dirty = 2;
        }

        // Pull one frame from the preview pipeline in photo/video mode.
        // View mode ignores camera frames — it renders the decoded JPEG
        // instead — but we still need the preview pipeline to keep running
        // so entering photo/video mode is instant.
        // An HDMI bridge legitimately has no frames for seconds at a
        // time: nothing plugged into the source, or the source
        // renegotiating after a mode change. For an image sensor a
        // missing frame is a glitch, and redrawing an identical HUD
        // ten times a second to no purpose is what the `continue`
        // below has always been there to avoid.
        const bool tolerate_no_frame = (sensor.kind == CAMERA_SENSOR_TC358743);

        bool got_preview_frame = false;
        int64_t t_wait_start = esp_timer_get_time();
        if (mode != MODE_VIEW) {
            if (camera_preview_wait_frame(100) == ESP_OK) {
                got_preview_frame = true;
            } else if (!tolerate_no_frame) {
                continue;
            }
        }
        int64_t t_after_wait = esp_timer_get_time();

        // Stream-loss recovery, bridge only. camera_preview_wait_frame
        // already blocked for 100 ms, so this counts in those units.
        // Not while recording: rebuilding the pipeline would stop the
        // muxer mid-file. The cooldown stops a permanently absent
        // source from rebuilding every four seconds forever.
        if (mode != MODE_VIEW && tolerate_no_frame) {
            if (got_preview_frame) {
                no_frame_streak_ms = 0;
            } else {
                no_frame_streak_ms += 100u;
                if (no_frame_streak_ms >= NO_FRAME_REBUILD_MS &&
                    esp_timer_get_time() >= stream_recovery_after_us &&
                    !video_is_recording()) {
                    ESP_LOGW(TAG, "no frames for %" PRIu32 " ms — rebuilding the pipeline",
                             no_frame_streak_ms);
                    no_frame_streak_ms       = 0;
                    stream_recovery_after_us = esp_timer_get_time() +
                                               (int64_t)NO_FRAME_COOLDOWN_MS * 1000;
                    switch_pipeline_to_source(&sensor, mode == MODE_VIDEO,
                                              preview_area_w, preview_area_h);
                    preview_bars_dirty = 2;
                }
            }
        }

        // Skip drawing + blit entirely if the display is still DMA-ing
        // the previous frame. With double buffering this means we just
        // drop a display frame — the camera pipeline and input handling
        // are never stalled by display DMA.
        bool display_ready = (xSemaphoreTake(s_blit_done, 0) == pdTRUE);
        int64_t t_after_bg    = t_after_wait;
        int64_t t_after_image = t_after_wait;
        int64_t t_after_hud   = t_after_wait;
        int64_t t_after_blit  = t_after_wait;

        if (display_ready) {
            // Only clear the HUD strip on every frame — the preview area
            // is immediately overwritten by the blit and the HUD strip is
            // the only region that needs a black background beneath the
            // translucent overlays. Cuts ~8 ms off the old full clear.
            fbdraw_fill_rect(&fb, (int)hud_area_x, 0,
                             (int)hud_area_w, (int)logical_h, BLACK);
            t_after_bg = esp_timer_get_time();

            if (mode == MODE_VIEW && viewer_has_image()) {
                // Also clear the preview area in view mode so stale camera
                // pixels from before entering view mode don't show through
                // the letterbox margins around the decoded JPEG.
                fbdraw_fill_rect(&fb, 0, 0,
                                 (int)preview_area_w, (int)preview_area_h, BLACK);
                preview_bars_dirty = 2;  // this frame's image overwrote them
                int img_x = ((int)preview_area_w - (int)viewer_get_width())  / 2;
                int img_y = ((int)preview_area_h - (int)viewer_get_height()) / 2;
                // Viewer still emits landscape-oriented RGB565 via PAX —
                // fall back to the CPU rotation copy until viewer.c is
                // ported to produce panel-native output.
                fbdraw_blit_rotated(&fb, img_x, img_y,
                                    (const uint16_t *)viewer_get_pixels(),
                                    viewer_get_width(), viewer_get_height());
            } else if (mode == MODE_CONFIG) {
                // Blank the preview area; the menu list is drawn below
                // the camera-preview branch so we skip that branch here.
                fbdraw_fill_rect(&fb, 0, 0,
                                 (int)preview_area_w, (int)preview_area_h, BLACK);
                preview_bars_dirty = 2;  // menu text sits where they were
                int mx = 20;
                int my = 30;
                fbdraw_hershey_string(&fb, WHITE, mx, my, "Configuration", 22);
                my += 36;
                fbdraw_hershey_string(&fb, WHITE, mx, my,
                                      "UP/DN select  SPACE toggle/cycle", 14);
                my += 28;
                const uint16_t DIM     = fbdraw_rgb(96, 96, 96);
                const int      row_h   = 26;
                const int      row_pad = 4;
                for (int i = 0; i < CFG_ITEM_COUNT; ++i) {
                    const cfg_item_t *it    = &g_cfg_items[i];
                    bool              avail = cfg_item_enabled(it);
                    bool              sel   = (i == g_cfg_sel);
                    uint16_t          col   = sel  ? (avail ? YELLOW : DIM)
                                                   : (avail ? WHITE  : DIM);
                    if (sel) {
                        fbdraw_fill_rect(&fb, mx - row_pad, my - row_pad,
                                         (int)preview_area_w - 2 * (mx - row_pad),
                                         row_h, MENU_HL_BG);
                    }
                    char row[80];
                    if (it->kind == CFG_KIND_DRIVER) {
                        const focus_driver_t *drv =
                            focus_driver_by_name((const char *)it->target);
                        const char *shown = drv ? drv->display_name : "???";
                        snprintf(row, sizeof(row), "%-9s < %s >",
                                 it->label, shown);
                    } else if (it->kind == CFG_KIND_INT) {
                        int iv = *(int *)it->target;
                        if (it->target == &g_cfg.hdmi_yuv_order) {
                            // The number alone means nothing; the name
                            // is what the reporter can compare against
                            // what they see on screen.
                            snprintf(row, sizeof(row), "%-9s < %d %s >",
                                     it->label, iv,
                                     YUV422_ORDER_NAMES[yuv422_order_clamp(iv)]);
                        } else {
                            snprintf(row, sizeof(row), "%-9s < %d >",
                                     it->label, iv);
                        }
                    } else if (it->kind == CFG_KIND_HDMI_PATH) {
                        hdmi_color_path_t hp = *(hdmi_color_path_t *)it->target;
                        snprintf(row, sizeof(row), "%-9s < %s >",
                                 it->label, hdmi_color_path_display_name(hp));
                    } else if (it->kind == CFG_KIND_MIC_TYPE) {
                        mic_type_t mt = *(mic_type_t *)it->target;
                        snprintf(row, sizeof(row), "%-9s < %s >",
                                 it->label, mic_type_display_name(mt));
                    } else {
                        // Greyed-out items say WHY. The reason is
                        // per-item: it used to be hardcoded to
                        // "(needs Focus)", which was fine while
                        // Autofocus was the only item that could be
                        // unavailable and became wrong the moment
                        // Auto Exp joined it.
                        const char *why = "";
                        if (!avail) {
                            why = (it->target == &g_cfg.auto_exposure)
                                      ? " (no AE on this sensor)"
                                      : " (needs Focus)";
                        }
                        bool v = *(bool *)it->target;
                        snprintf(row, sizeof(row), "[%c] %s%s",
                                 v ? 'x' : ' ', it->label, why);
                    }
                    // The probe row drives GPIO6, which is the camera
                    // connector's LED line and also internal expansion
                    // pin E2 (camera.md section 5). Anyone enabling it
                    // should see that it is not like the other rows.
                    if (it->target == &g_cfg.hdmi_probe && avail) {
                        col = sel ? YELLOW : RED;
                    }
                    fbdraw_hershey_string(&fb, col, mx, my, row, 18);
                    my += row_h;
                }
            } else if (mode != MODE_VIEW && !got_preview_frame) {
                // No signal. Fill the whole preview area, which also
                // takes care of the letterbox margins, and say so —
                // an unexplained black rectangle reads as a crash.
                fbdraw_fill_rect(&fb, 0, 0,
                                 (int)preview_area_w, (int)preview_area_h, BLACK);
                const int   ns_font = 28;
                const char *ns_text = "NO SIGNAL";
                int ns_w = fbdraw_hershey_string_width(ns_text, ns_font);
                fbdraw_hershey_string(&fb, fbdraw_rgb(96, 96, 96),
                                      ((int)preview_area_w - ns_w) / 2,
                                      ((int)preview_area_h - ns_font) / 2,
                                      ns_text, ns_font);
                // The margins we just painted over are ours again, so
                // the real preview has to repaint them when it returns.
                preview_bars_dirty = 2;
            } else if (mode != MODE_VIEW) {
                // camera_pipeline's PPA produced a 16:9 preview letterboxed
                // into the 5:4 (600x480) preview area. The PPA output is
                // stored panel-native: pw columns × ph rows, where pw is
                // the narrower dimension (337 at 5/16 scale) and ph covers
                // the full preview-area width in user space (600). Center
                // it horizontally in the 480-wide panel range, which
                // corresponds to vertical centring in the user's view.
                uint32_t pw = camera_preview_get_width();
                uint32_t ph = camera_preview_get_height();
                int panel_x_off = ((int)fb.panel_w - (int)pw) / 2;
                if (panel_x_off < 0) panel_x_off = 0;

                // ph is the preview's extent along user-x (panel_y ==
                // user_x). It only fills the preview area exactly when
                // the PPA's k/16 scale happens to divide evenly: the
                // OV5647's 1920 wide at 5/16 gives exactly 600, but the
                // OV9281's 1280 at 7/16 gives 560, leaving 40 user
                // columns this branch never writes. Centre the image
                // and clear both pillars, or that strip keeps whatever
                // each of the two buffers last had in it — which is the
                // splash screen, alternating, i.e. a flashing bar.
                int panel_y_off = ((int)preview_area_w - (int)ph) / 2;
                if (panel_y_off < 0) panel_y_off = 0;

                // A format switch (PHOTO<->VIDEO on the OV5647, or the
                // teardown/rebuild around a photo capture) moves the
                // margins, which leaves the old ones painted where the
                // new image doesn't reach.
                if (pw != preview_bars_pw || ph != preview_bars_ph) {
                    preview_bars_pw    = pw;
                    preview_bars_ph    = ph;
                    preview_bars_dirty = 2;
                }

                // Nothing writes into the margins between repaints — the
                // blit covers the middle and the HUD stays in its own
                // strip — so this runs on a mode change, a geometry
                // change, or after the banner has drawn over them, and
                // costs nothing on the frames in between.
                if (preview_bars_dirty > 0) {
                    preview_bars_dirty--;

                    // Top and bottom letterbox bars.
                    int top_bar_h = (int)fb.user_h - (panel_x_off + (int)pw);
                    int bot_bar_y = (int)fb.user_h - panel_x_off;
                    int bot_bar_h = panel_x_off;
                    if (top_bar_h > 0) {
                        fbdraw_fill_rect(&fb, 0, 0,
                                         (int)preview_area_w, top_bar_h, BLACK);
                    }
                    if (bot_bar_h > 0) {
                        fbdraw_fill_rect(&fb, 0, bot_bar_y,
                                         (int)preview_area_w, bot_bar_h, BLACK);
                    }
                    // ... and the left/right pillars, in user-x. Tested
                    // independently: an odd shortfall centres to an
                    // uneven split, so the right pillar can exist when the
                    // left one has been rounded away.
                    const int right_x = panel_y_off + (int)ph;
                    if (panel_y_off > 0) {
                        fbdraw_fill_rect(&fb, 0, 0,
                                         panel_y_off, (int)preview_area_h, BLACK);
                    }
                    if (right_x < (int)preview_area_w) {
                        fbdraw_fill_rect(&fb, right_x, 0,
                                         (int)preview_area_w - right_x,
                                         (int)preview_area_h, BLACK);
                    }
                }

                fbdraw_blit_panel(&fb, panel_x_off, panel_y_off,
                                  (const uint16_t *)camera_preview_get_pixels(),
                                  pw, ph);
            }
            t_after_image = esp_timer_get_time();

            // Manual focus stepping. A full sweep across the driver's
            // range takes ~4 s, i.e. 256 steps/s ≈ 3906 µs per step.
            // We scale steps by the elapsed wall time since the last
            // step so a slow frame loop doesn't make the scan feel
            // jittery.
            const focus_driver_t *fd = focus_active();
            if (g_focus_dir != 0 && g_focus_present && fd &&
                mode != MODE_VIEW && mode != MODE_CONFIG) {
                int64_t now  = esp_timer_get_time();
                int64_t dt   = now - g_focus_last_us;
                int     step = (int)((dt * 256) / 1000000);
                if (step > 0) {
                    int32_t np = (int32_t)g_focus_pos + g_focus_dir * step;
                    if (np < (int32_t)fd->pos_min) np = fd->pos_min;
                    if (np > (int32_t)fd->pos_max) np = fd->pos_max;
                    if ((uint16_t)np != g_focus_pos) {
                        g_focus_pos = (uint16_t)np;
                        focus_set_position(g_focus_pos);
                    }
                    g_focus_last_us = now;
                }
            }

            // Software auto-exposure tick. Self-gating and internally
            // rate-limited, so calling it every frame is correct and
            // costs a timestamp compare when it has nothing to do. Run
            // in every mode: the sensor keeps streaming behind the
            // viewer and the config menu, and coming back to a
            // correctly exposed frame beats coming back to a dark one.
            autoexposure_tick(&sensor);

            // Hardware autofocus tick. Skipped entirely when AF is
            // disabled (autofocus_tick is a no-op in that case, but
            // the explicit gate keeps the cost obvious here).
            if (g_focus_present && g_cfg.autofocus_enabled &&
                mode != MODE_VIEW && mode != MODE_CONFIG) {
                autofocus_tick(&g_focus_pos);
            }

            // The HUD strip is hidden in fullscreen; hud_font is not,
            // because the transient banner below still uses it.
            const int hud_font = 16;
            if (!layout_fullscreen) {
                // HUD strip on the right. All coordinates are in the 200-pixel
                // wide user-space strip starting at hud_area_x.
                const int hud_pad_x = (int)hud_area_x + 10;
                const int hud_line  = hud_font + 4;
                int hud_y = 14;

                // The strip is a fixed 480 px tall and three of the blocks
                // below are variable-height (audio meter, exposure, focus),
                // so recording video with both a mic and a focus driver
                // active can run them into the sensor-name footer pinned at
                // y=458. Drop whatever no longer fits instead of
                // overprinting it — a missing hint line is recoverable, an
                // unreadable one is not.
                #define HUD_BOTTOM_Y   440
                #define HUD_TEXT_LINE(col, str)                                        \
                    do {                                                               \
                        if (hud_y + hud_font <= HUD_BOTTOM_Y) {                        \
                            fbdraw_hershey_string(&fb, (col), hud_pad_x, hud_y,        \
                                                  (str), hud_font);                    \
                            hud_y += hud_line;                                         \
                        }                                                              \
                    } while (0)

                // Mode header in a contrasting colour.
                fbdraw_hershey_string(&fb, WHITE, hud_pad_x, hud_y,
                                      mode_name(mode), 20);
                hud_y += 28;

                // Key hint lines: 32x32 colour icon + label, with the
                // text fallback ("F1", etc.) used when the launcher icon
                // PNGs aren't installed yet.
                #define KEY_ROW_H    32
                #define KEY_ICON_GAP 6
                #define KEY_TEXT_DY  ((KEY_ROW_H - hud_font) / 2)
                const struct {
                    icon_key_t  icon;
                    const char *fallback;
                    const char *label;
                } krows[] = {
                    { ICON_F1,  "F1",  "view"   },
                    { ICON_F2,  "F2",  "photo"  },
                    { ICON_F3,  "F3",  "video"  },
                    { ICON_F4,  "F4",  "Config" },
                    { ICON_F5,  "F5",  "Fullscreen" },
                    { ICON_ESC, "Esc", "exit"   },
                };
                // While recording, every one of these keys is refused
                // — a mode switch or an exit would stop the muxer
                // mid-file. Listing them anyway invites exactly the
                // brushed keypress the refusal exists to survive, so
                // say what the state is instead. Dropping the rows also
                // gives the strip back ~170 px, which is what the
                // recording layout (REC time, stop hint, audio meter)
                // needs and never used to have.
                if (video_is_recording()) {
                    fbdraw_hershey_string(&fb, HUD_SEP, hud_pad_x, hud_y,
                                          "keys locked", hud_font);
                    hud_y += hud_line + 6;
                }
                for (size_t k = 0;
                     !video_is_recording() && k < sizeof(krows) / sizeof(krows[0]);
                     k++) {
                    // F5 does nothing outside photo and video mode.
                    if (krows[k].icon == ICON_F5 &&
                        mode != MODE_PHOTO && mode != MODE_VIDEO) {
                        continue;
                    }
                    int label_x = hud_pad_x;
                    if (icons_get(krows[k].icon)) {
                        icons_blit(&fb, krows[k].icon, hud_pad_x, hud_y);
                        label_x = hud_pad_x + icons_width(krows[k].icon) + KEY_ICON_GAP;
                    } else {
                        fbdraw_hershey_string(&fb, WHITE, hud_pad_x, hud_y + KEY_TEXT_DY,
                                              krows[k].fallback, hud_font);
                        label_x = hud_pad_x + 36;
                    }
                    fbdraw_hershey_string(&fb, WHITE, label_x, hud_y + KEY_TEXT_DY,
                                          krows[k].label, hud_font);
                    hud_y += KEY_ROW_H + 2;
                }
                hud_y += 4;

                // Mode-specific hint and state.
                switch (mode) {
                    case MODE_PHOTO:
                        fbdraw_hershey_string(&fb, WHITE, hud_pad_x, hud_y, "SPACE photo", hud_font);
                        hud_y += hud_line;
                        if (printer_ui_enabled()) {
                            fbdraw_hershey_string(&fb, WHITE, hud_pad_x, hud_y, "P print", hud_font);
                            hud_y += hud_line;
                            fbdraw_hershey_string(&fb, printer_status_colour(), hud_pad_x,
                                                  hud_y, printer_status_line(), hud_font);
                            hud_y += hud_line;
                        }
                        break;
                    case MODE_VIDEO:
                        if (video_is_recording()) {
                            uint32_t ms = video_recording_duration_ms();
                            uint32_t s  = ms / 1000u;
                            char rec_line[32];
                            snprintf(rec_line, sizeof(rec_line), "REC %02u:%02u",
                                     (unsigned)(s / 60u), (unsigned)(s % 60u));
                            fbdraw_hershey_string(&fb, RED, hud_pad_x, hud_y, rec_line, hud_font);
                            hud_y += hud_line;
                            fbdraw_hershey_string(&fb, WHITE, hud_pad_x, hud_y, "SPACE stop", hud_font);
                            hud_y += hud_line;
                        } else {
                            fbdraw_hershey_string(&fb, WHITE, hud_pad_x, hud_y, "SPACE rec", hud_font);
                            hud_y += hud_line;
                        }
                        // Audio level meter. Shown whenever the mic is
                        // actually running so the user can verify at a
                        // glance that sound is reaching the chip — no
                        // need to record, transfer and play back a clip
                        // just to check wiring / enable. Peak value is
                        // [0..32767]; we map it to a bar that fills the
                        // HUD strip width minus the pad on either side.
                        if (microphone_is_running()) {
                            // Digital gain readout. Shown above the peak
                            // bar so the user knows what VOL+/- adjusts
                            // without having to enter the config menu.
                            // mic_gain is a step on a ~3 dB ladder, so we
                            // show the step (what VOL+/- and the config
                            // menu move) alongside the factor it actually
                            // applies.
                            char gain_line[24];
                            snprintf(gain_line, sizeof(gain_line),
                                     "Gain %d (%dx)", g_cfg.mic_gain,
                                     microphone_gain_multiplier(g_cfg.mic_gain));
                            fbdraw_hershey_string(&fb, WHITE, hud_pad_x, hud_y,
                                                  gain_line, hud_font);
                            hud_y += hud_line;

                            uint16_t peak    = microphone_peak_level();
                            int      bar_x   = hud_pad_x;
                            int      bar_w   = (int)hud_area_w - 20;
                            int      bar_h   = 8;
                            int      fill_w  = (int)((uint32_t)peak * (uint32_t)bar_w / 32768u);
                            if (fill_w > bar_w) fill_w = bar_w;
                            // Colour shifts green → yellow → red as the
                            // signal approaches clipping, matching the
                            // convention every audio tool on the planet
                            // uses so the user reads it instantly.
                            uint16_t fill_col =
                                (peak > 26000) ? RED :
                                (peak > 16000) ? YELLOW :
                                                 fbdraw_rgb(0, 200, 0);
                            fbdraw_fill_rect(&fb, bar_x, hud_y, bar_w, bar_h, HUD_BG);
                            if (fill_w > 0) {
                                fbdraw_fill_rect(&fb, bar_x, hud_y, fill_w, bar_h, fill_col);
                            }
                            hud_y += bar_h + 4;
                        }
                        break;
                    case MODE_VIEW:
                        if (viewer_has_image()) {
                            char line[32];
                            snprintf(line, sizeof(line), "%d / %d",
                                     viewer_get_index() + 1, viewer_get_total());
                            fbdraw_hershey_string(&fb, WHITE, hud_pad_x, hud_y, line, hud_font);
                            hud_y += hud_line;
                            fbdraw_hershey_string(&fb, WHITE, hud_pad_x, hud_y, "< newer", hud_font); hud_y += hud_line;
                            fbdraw_hershey_string(&fb, WHITE, hud_pad_x, hud_y, "> older", hud_font); hud_y += hud_line;
                            if (printer_ui_enabled()) {
                                fbdraw_hershey_string(&fb, WHITE, hud_pad_x, hud_y, "P print", hud_font);
                                hud_y += hud_line;
                                fbdraw_hershey_string(&fb, printer_status_colour(), hud_pad_x,
                                                      hud_y, printer_status_line(), hud_font);
                                hud_y += hud_line;
                            }
                        } else {
                            fbdraw_hershey_string(&fb, WHITE, hud_pad_x, hud_y, "no pics", hud_font);
                            hud_y += hud_line;
                        }
                        break;
                    case MODE_CONFIG:
                        fbdraw_hershey_string(&fb, WHITE, hud_pad_x, hud_y, "UP/DN sel",   hud_font); hud_y += hud_line;
                        fbdraw_hershey_string(&fb, WHITE, hud_pad_x, hud_y, "SPACE tog",   hud_font); hud_y += hud_line;
                        fbdraw_hershey_string(&fb, WHITE, hud_pad_x, hud_y, "F4/Esc back", hud_font); hud_y += hud_line;
                        break;
                }

                // Exposure readout. Drawn identically in PHOTO and VIDEO
                // so the value you trim while framing is visibly the same
                // value you record with — on a sensor with no on-chip AE
                // this is the single most important number on the screen.
                // The step is what Q/A move; the line underneath is what
                // actually reached the registers, which is what you need
                // when a frame comes back black and you're deciding
                // between "wrong exposure" and "wrong wiring".
                if ((mode == MODE_PHOTO || mode == MODE_VIDEO) &&
                    (camera_sensor_has_manual_exposure(&sensor) ||
                     auto_exposure_possible(&sensor))) {
                    hud_y += 10;
                    fbdraw_fill_rect(&fb, hud_pad_x, hud_y,
                                     (int)hud_area_w - 20, 1, HUD_SEP);
                    hud_y += 8;

                    // Three states share this block, and the first line
                    // says which one is driving: our software AE loop, the
                    // sensor's own on-chip loop, or the user.
                    char bl[24];
                    char el[24];
                    uint16_t bcol = WHITE;
                    camera_exposure_t shown = g_bright_now;

                    if (autoexposure_is_enabled() && autoexposure_available()) {
                        autoexposure_last_exposure(&shown);
                        switch (autoexposure_hud_state()) {
                            case AE_HUD_LOCKED:
                                snprintf(bl, sizeof(bl), "AE lock %d",
                                         autoexposure_hud_luma());
                                break;
                            case AE_HUD_LIMIT:
                                // Out of sensor range — the scene is beyond
                                // what exposure and gain together can reach.
                                // Worth saying so, or a stuck-looking loop
                                // reads as a bug.
                                snprintf(bl, sizeof(bl), "AE limit %d",
                                         autoexposure_hud_luma());
                                bcol = YELLOW;
                                break;
                            case AE_HUD_HUNTING:
                                snprintf(bl, sizeof(bl), "AE hunt %d",
                                         autoexposure_hud_luma());
                                break;
                            case AE_HUD_OFF:
                            default:
                                // Unreachable while the statistics block is
                                // up — kept so a future state doesn't fall
                                // through to a stale label.
                                snprintf(bl, sizeof(bl), "AE ...");
                                break;
                        }
                    } else if (g_bright_manual) {
                        snprintf(bl, sizeof(bl), "Bright %d/%d",
                                 g_bright_step, CAMERA_BRIGHT_MAX);
                    } else {
                        snprintf(bl, sizeof(bl), "Bright AUTO");
                    }

                    if (shown.exposure_us > 0) {
                        const uint32_t us = shown.exposure_us;
                        const unsigned gi = (unsigned)(shown.gain_q4 / 16u);
                        const unsigned gf = (unsigned)(((shown.gain_q4 % 16u) * 10u) / 16u);
                        if (us >= 1000u) {
                            snprintf(el, sizeof(el), "%u.%ums %u.%ux",
                                     (unsigned)(us / 1000u),
                                     (unsigned)((us % 1000u) / 100u), gi, gf);
                        } else {
                            snprintf(el, sizeof(el), "%uus %u.%ux", (unsigned)us, gi, gf);
                        }
                        // Amber once the frame period has run out of room
                        // and further light is being bought with analog
                        // gain instead of time — i.e. from here up you are
                        // trading noise for brightness.
                        if (shown.exposure_capped && bcol == WHITE) bcol = YELLOW;
                    } else {
                        // Nothing has written the registers: the sensor's
                        // own AE loop is in charge and we never asked it
                        // what it settled on.
                        snprintf(el, sizeof(el), "sensor AE");
                    }

                    // The hint says what the keys do from HERE, not in
                    // general. "Step below the bottom rung to get back to
                    // automatic" is not a thing anyone guesses, so the
                    // bottom rung says it out loud.
                    const char *hint = "Q/A bright";
                    if (!g_bright_manual) {
                        hint = "Q/A manual";
                    } else if (g_bright_step == CAMERA_BRIGHT_MIN &&
                               auto_exposure_possible(&sensor)) {
                        hint = "A = auto";
                    }

                    HUD_TEXT_LINE(bcol, bl);
                    HUD_TEXT_LINE(bcol, el);
                    HUD_TEXT_LINE(WHITE, hint);
                }

                // Focus readout — visible whenever a focus driver is
                // active and we're not in the config menu (the menu shows
                // the state already) or the file viewer. Drawn as its own
                // block separated from the interaction hints above by a
                // gap and a thin divider line so it reads as a state
                // panel rather than another keybinding.
                if (g_focus_present &&
                    mode != MODE_VIEW && mode != MODE_CONFIG) {
                    hud_y += 14;  // gap above the focus block
                    fbdraw_fill_rect(&fb, hud_pad_x, hud_y,
                                     (int)hud_area_w - 20, 1, HUD_SEP);
                    hud_y += 8;

                    char fl[16];
                    snprintf(fl, sizeof(fl), "Focus %4u", (unsigned)g_focus_pos);
                    HUD_TEXT_LINE(WHITE, fl);

                    const char *af_msg = "AF: none";
                    if (g_cfg.autofocus_enabled) {
                        switch (autofocus_hud_state()) {
                            case AF_HUD_SEARCH:   af_msg = "AF: searching"; break;
                            case AF_HUD_LOCK:     af_msg = "AF: locked";    break;
                            case AF_HUD_OVERRIDE: af_msg = "AF: manual";    break;
                            default:              af_msg = "AF: off";       break;
                        }
                    }
                    HUD_TEXT_LINE(WHITE, af_msg);

                    char dl[24];
                    snprintf(dl, sizeof(dl), "DRV: %s", focus_active_name());
                    HUD_TEXT_LINE(WHITE, dl);

                    HUD_TEXT_LINE(WHITE, "UP/DN focus");
                }
                #undef HUD_TEXT_LINE
                #undef HUD_BOTTOM_Y

                // Sensor model footer at the bottom of the HUD strip.
                // Pinned to a fixed y rather than appended to hud_y so it
                // never collides with whatever the variable-height blocks
                // above it (audio meter, focus readout) push down to.
                fbdraw_hershey_string(&fb, WHITE, hud_pad_x, 458,
                                      camera_sensor_name(&sensor), hud_font);
            }  // !fullscreen

            // Transient banner (e.g. "Saved IMG_xxx.jpg"). Draw it
            // left-aligned over the preview area so long filenames
            // aren't clipped by the narrow HUD strip.
            if (banner_text[0] && xTaskGetTickCount() < banner_until) {
                int banner_y = (int)logical_h - 50;
                fbdraw_fill_rect(&fb, 0, banner_y,
                                 (int)preview_area_w, 40, BANNER_BG);
                fbdraw_hershey_string(&fb, WHITE, 10, banner_y + 12,
                                      banner_text, hud_font);
                // The banner strip spans the full preview width, so it
                // sits on top of the bottom letterbox bar and both
                // pillars. Keep them marked dirty for as long as it is
                // up, which also covers the two frames after it goes.
                preview_bars_dirty = 2;
            } else {
                banner_text[0] = 0;
            }
            t_after_hud = esp_timer_get_time();

            // Submit the completed frame to the display and swap to the
            // other buffer so the next iteration draws into a clean
            // buffer while DMA reads the one we just submitted.
            esp_lcd_panel_draw_bitmap(s_panel, 0, 0,
                                      display_h_res, display_v_res, fb.pixels);
            fbdraw_swap(&fb);
            t_after_blit = esp_timer_get_time();
        }

        // A boot-time setting was changed. The banner announcing it has
        // now been submitted to the panel, so it is safe to go.
        if (restart_at && xTaskGetTickCount() >= restart_at) {
            restart_into_app();
        }

        // Dump per-stage timings every ~1 s so we can see which step
        // dominates. Remove once the main loop is fast enough.
        static int prof_n = 0;
        if (++prof_n >= 15) {
            prof_n = 0;
            /*
            ESP_LOGI(TAG, "loop: wait=%lld bg=%lld img=%lld hud=%lld blit=%lld ready=%d (us)",
                     (long long)(t_after_wait  - t_wait_start),
                     (long long)(t_after_bg    - t_after_wait),
                     (long long)(t_after_image - t_after_bg),
                     (long long)(t_after_hud   - t_after_image),
                     (long long)(t_after_blit  - t_after_hud),
                     display_ready);
             */
        }

        // Cat printer: in photo mode this pays the same freeze-the-preview
        // cost as a photo capture, because camera_photo_snapshot() does its
        // own stop-stream/snapshot/resume internally. The dithered bitmap is
        // then handed to a background task, so the multi-second BLE transfer
        // does not block the UI loop.
        if (print_pending) {
            print_pending = false;
            if (video_is_recording()) {
                // The transfer task runs at the same priority as the video
                // encoder and would be contending with it for seconds.
                SHOW_BANNER("Recording - stop first");
            } else if (!catprinter_is_ready()) {
                SHOW_BANNER("Printer not connected");
            } else if (catprinter_is_busy()) {
                SHOW_BANNER("Printer busy");
            } else if (mode == MODE_VIEW) {
                // The viewer already holds a decoded, pre-scaled RGB565
                // bitmap of what is on screen — no snapshot needed, and the
                // printer downscales to 384 dots anyway.
                if (viewer_has_image()) {
                    esp_err_t err = catprinter_print_rgb565(
                        (const uint16_t *)viewer_get_pixels(),
                        viewer_get_width(), viewer_get_height());
                    if (err == ESP_OK) {
                        SHOW_BANNER("Printing...");
                    } else {
                        SHOW_BANNER("Print failed (%d)", err);
                    }
                }
            } else {
                uint8_t  *snap   = NULL;
                uint32_t  snap_w = 0, snap_h = 0;
                esp_err_t err = camera_photo_snapshot(&snap, &snap_w, &snap_h);
                if (err == ESP_OK && snap != NULL) {
                    err = catprinter_print_rgb565((const uint16_t *)snap,
                                                  snap_w, snap_h);
                    heap_caps_free(snap);
                    if (err == ESP_OK) {
                        SHOW_BANNER("Printing...");
                    } else {
                        SHOW_BANNER("Print failed (%d)", err);
                    }
                } else {
                    SHOW_BANNER("Snapshot failed (%d)", err);
                }
            }
        }

        // Photo capture: the preview pipeline is torn down and rebuilt
        // at 1920x1080 inside photo_capture(), so the UI is frozen on
        // the last blitted frame for most of a second.
        if (space_pending) {
            space_pending = false;
            if (mode == MODE_PHOTO) {
                char saved_path[128] = {0};
                esp_err_t err = photo_capture(&sensor, preview_area_w, preview_area_h,
                                              PREVIEW_TARGET_FPS,
                                              DCIM_PATH,
                                              saved_path, sizeof(saved_path));
                if (err == ESP_OK && saved_path[0]) {
                    const char *basename = strrchr(saved_path, '/');
                    basename = basename ? basename + 1 : saved_path;
                    SHOW_BANNER("Saved %.48s", basename);
                } else {
                    SHOW_BANNER("Capture failed (%d)", err);
                }
            } else if (mode == MODE_VIDEO) {
                if (video_is_recording()) {
                    esp_err_t err = video_record_stop();
                    if (err == ESP_OK) {
                        SHOW_BANNER("Recording stopped");
                    } else {
                        SHOW_BANNER("Stop failed (%d)", err);
                    }
                } else {
                    char vid_path[128] = {0};
                    esp_err_t err = video_record_start(DCIM_PATH, vid_path, sizeof(vid_path));
                    if (err == ESP_OK && vid_path[0]) {
                        const char *basename = strrchr(vid_path, '/');
                        basename = basename ? basename + 1 : vid_path;
                        SHOW_BANNER("Rec %.48s", basename);
                    } else {
                        SHOW_BANNER("Rec start failed (%d)", err);
                    }
                }
            }
        }

        // Flush a pending brightness change to the SD card once the
        // user has stopped tapping Q/A. Held keys repeat, and one card
        // write per repeat would stall the preview for no reason.
        if (g_bright_save_at != 0 && esp_timer_get_time() >= g_bright_save_at) {
            g_bright_save_at = 0;
            config_save(&g_cfg);
        }

        // The UI is done with s_preview_buffer (if we actually consumed
        // a frame this iteration). Releasing render_ready lets the render
        // task start the next PPA transform. In view mode we never took
        // a frame, so nothing to release — the render task will keep
        // dropping frames while we show the decoded JPEG.
        if (got_preview_frame) {
            camera_preview_give_render_ready();
        }

        // View mode doesn't block on camera frames, so throttle the loop
        // manually to ~30 Hz so we aren't spinning at 100% CPU while
        // showing a static image. Key events still arrive on the next
        // iteration within 33 ms which feels responsive.
        if (mode == MODE_VIEW) {
            vTaskDelay(pdMS_TO_TICKS(33));
        }
    }
}
