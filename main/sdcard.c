#include "sdcard.h"
#include "bsp/storage.h"
#include "esp_log.h"

static const char* TAG = "sdcard";
static bool mounted = false;

// Mounting goes through the BSP instead of a private SDMMC setup. Since BSP 2,
// bsp_device_initialize() calls bsp_storage_initialize(), which claims the SD
// card power control on on-chip LDO channel 4. A private
// sd_pwr_ctrl_new_on_chip_ldo() then fails with the channel already acquired
// and the card never mounts, which shows up here as "no SD card" and a camera
// that refuses to save anything.
//
// What the BSP mount does is the same setup this file used to open-code:
// SDMMC slot 0, 4-bit, SDMMC_FREQ_HIGHSPEED (40 MHz), the Tanmatsu pinout, a
// 2 KiB internal DMA bounce buffer, 10 files and a 16 KiB allocation unit.
// The card is also power cycled (bus lines pulled low first) before mounting.
//
// Throughput note: the per-file speedups this app relies on are NOT part of
// the mount. They are the stdio buffers in main/fastopen.c (internal
// DMA-capable RAM, CONFIG_FATFS_STDIO_BUF_SIZE each, for every /sd and /int
// file) plus the FATFS knobs in sdkconfigs/tanmatsu. Those keep working
// because the BSP mounts at the same "/sd" mountpoint that fastopen's path
// check matches. Losing them would slow photo and AVI writes down badly, so
// keep the mountpoint "/sd" and CONFIG_FATFS_ALLOC_PREFER_EXTRAM=n.
esp_err_t sdcard_init(void) {
    if (mounted) return ESP_OK;

    esp_err_t res = bsp_storage_mount_advanced(BSP_STORAGE_TYPE_SDCARD, "/sd", 10, false);
    if (res != ESP_OK) {
        ESP_LOGE(TAG, "Failed to mount SD card: %s", esp_err_to_name(res));
        ESP_LOGE(TAG, "HINT: Please verify if there is an SD card inserted into the SD slot. Then, try rebooting the board.");
        return res;
    }

    mounted = true;
    return ESP_OK;
}

bool sdcard_is_mounted(void) {
    return mounted;
}
