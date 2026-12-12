#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_log.h"

#include "lsm6ds.h"
#include "data_pipeline.h"
#include "usb_stream.h"
#include "wifi_udp.h"
#include "flash_logger.h"

static const char *TAG = "main";

/* Firmware identity. Bump FW_VERSION whenever the firmware changes; the build
 * timestamp comes from the compiler so every rebuild is distinguishable. The
 * host reads this over serial to confirm which firmware is actually flashed. */
#define FW_VERSION  "2.3.3"
#define FW_BUILD    __DATE__ " " __TIME__

static void fw_print(void)
{
    printf("VER fw=%s build=" FW_BUILD "\r\n", FW_VERSION);
}

/* ------------------------------------------------------------------ *
 * Runtime configuration, persisted in NVS.
 *
 * ODR and full-scale used to be compile-time only, so every change meant a
 * rebuild + reflash and juggling the serial port between WSL and Windows.
 * They now live in NVS: the host edits them over the console and they survive
 * a power cycle. Kconfig values are only the factory defaults.
 * ------------------------------------------------------------------ */
#define CFG_NVS_NS   "imu_cfg"
#define CFG_KEY_ODR  "odr"
#define CFG_KEY_AFS  "accfs"
#define CFG_KEY_GFS  "gyrfs"
#define CFG_KEY_W_SSID  "w_ssid"
#define CFG_KEY_W_PASS  "w_pass"
#define CFG_KEY_W_IP    "w_ip"
#define CFG_KEY_W_PORT  "w_port"
#define CFG_KEY_W_BATCH "w_batch"
#define CFG_KEY_W_EN    "w_en"

static uint16_t s_cfg_odr;
static uint8_t  s_cfg_afs;
static uint16_t s_cfg_gfs;

/* Wi-Fi UDP parameters are runtime config too (same NVS namespace), so the
 * host can push them over the console without a rebuild, just like ODR/FS. */
static char s_w_ssid[32] = "MyWiFiSSID";
static char s_w_pass[64] = "MyWiFiPassword";
static char s_w_ip[64] = "192.168.1.100";
static uint16_t s_w_port = 5005;
static uint16_t s_w_batch = 20;
static bool s_w_en = false;

static void cfg_load_defaults(void)
{
    s_cfg_odr = CONFIG_IMU_ODR_HZ;
    s_cfg_afs = CONFIG_IMU_ACCEL_FS_G;
    s_cfg_gfs = CONFIG_IMU_GYRO_FS_DPS;

#ifdef CONFIG_IMU_WIFI_ENABLE
    snprintf(s_w_ssid, sizeof(s_w_ssid), "%s", CONFIG_IMU_WIFI_SSID);
    snprintf(s_w_pass, sizeof(s_w_pass), "%s", CONFIG_IMU_WIFI_PASSWORD);
    snprintf(s_w_ip, sizeof(s_w_ip), "%s", CONFIG_IMU_UDP_TARGET_IP);
    s_w_port = CONFIG_IMU_UDP_TARGET_PORT;
    s_w_batch = CONFIG_IMU_UDP_BATCH_FRAMES;
#else
    snprintf(s_w_ssid, sizeof(s_w_ssid), "%s", "MyWiFiSSID");
    snprintf(s_w_pass, sizeof(s_w_pass), "%s", "MyWiFiPassword");
    snprintf(s_w_ip, sizeof(s_w_ip), "%s", "192.168.1.100");
    s_w_port = 5005;
    s_w_batch = 20;
#endif
}

static void cfg_load_nvs(void)
{
    cfg_load_defaults();

    nvs_handle_t h;
    if (nvs_open(CFG_NVS_NS, NVS_READONLY, &h) != ESP_OK) {
        ESP_LOGI(TAG, "no stored config, using Kconfig defaults");
        return;
    }

    uint16_t odr = 0, gfs = 0;
    uint8_t  afs = 0;
    if (nvs_get_u16(h, CFG_KEY_ODR, &odr) == ESP_OK) s_cfg_odr = odr;
    if (nvs_get_u8(h, CFG_KEY_AFS, &afs) == ESP_OK)  s_cfg_afs = afs;
    if (nvs_get_u16(h, CFG_KEY_GFS, &gfs) == ESP_OK) s_cfg_gfs = gfs;

    size_t len = sizeof(s_w_ssid);
    nvs_get_str(h, CFG_KEY_W_SSID, s_w_ssid, &len);
    len = sizeof(s_w_pass);
    nvs_get_str(h, CFG_KEY_W_PASS, s_w_pass, &len);
    len = sizeof(s_w_ip);
    nvs_get_str(h, CFG_KEY_W_IP, s_w_ip, &len);
    uint16_t port = 0, batch = 0;
    uint8_t  wen = 0;
    if (nvs_get_u16(h, CFG_KEY_W_PORT, &port) == ESP_OK)  s_w_port = port;
    if (nvs_get_u16(h, CFG_KEY_W_BATCH, &batch) == ESP_OK) s_w_batch = batch;
    if (nvs_get_u8(h, CFG_KEY_W_EN, &wen) == ESP_OK)       s_w_en = (wen != 0);
    nvs_close(h);

    ESP_LOGI(TAG, "stored config: ODR=%u Hz, accel=%u g, gyro=%u dps",
             (unsigned)s_cfg_odr, (unsigned)s_cfg_afs, (unsigned)s_cfg_gfs);
    ESP_LOGI(TAG, "stored wifi: en=%u ssid=%s -> %s:%u batch=%u",
             (unsigned)s_w_en, s_w_ssid, s_w_ip, (unsigned)s_w_port,
             (unsigned)s_w_batch);
}

static esp_err_t cfg_save_nvs(void)
{
    nvs_handle_t h;
    esp_err_t ret = nvs_open(CFG_NVS_NS, NVS_READWRITE, &h);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = nvs_set_u16(h, CFG_KEY_ODR, s_cfg_odr);
    if (ret == ESP_OK) ret = nvs_set_u8(h, CFG_KEY_AFS, s_cfg_afs);
    if (ret == ESP_OK) ret = nvs_set_u16(h, CFG_KEY_GFS, s_cfg_gfs);
    if (ret == ESP_OK) ret = nvs_set_str(h, CFG_KEY_W_SSID, s_w_ssid);
    if (ret == ESP_OK) ret = nvs_set_str(h, CFG_KEY_W_PASS, s_w_pass);
    if (ret == ESP_OK) ret = nvs_set_str(h, CFG_KEY_W_IP, s_w_ip);
    if (ret == ESP_OK) ret = nvs_set_u16(h, CFG_KEY_W_PORT, s_w_port);
    if (ret == ESP_OK) ret = nvs_set_u16(h, CFG_KEY_W_BATCH, s_w_batch);
    if (ret == ESP_OK) ret = nvs_set_u8(h, CFG_KEY_W_EN, s_w_en ? 1 : 0);
    if (ret == ESP_OK) ret = nvs_commit(h);
    nvs_close(h);
    return ret;
}

static void cfg_reset_nvs(void)
{
    nvs_handle_t h;
    if (nvs_open(CFG_NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_erase_all(h);
        nvs_commit(h);
        nvs_close(h);
    }
    cfg_load_defaults();
}

/* Single line, fixed key=value layout so the host can parse it out of the
 * binary stream without guessing. */
static void cfg_print(void)
{
    uint16_t odr = 0;
    uint8_t  afs = 0;
    uint16_t gfs = 0;
    data_pipeline_get_config(&odr, &afs, &gfs);
    printf("CFG odr=%u accfs=%u gyrfs=%u\r\n",
           (unsigned)odr, (unsigned)afs, (unsigned)gfs);
    printf("WIFI en=%u ssid=%s ip=%s port=%u batch=%u conn=%u\r\n",
           (unsigned)s_w_en, s_w_ssid, s_w_ip, (unsigned)s_w_port,
           (unsigned)s_w_batch, (unsigned)wifi_udp_is_connected());
    fw_print();
}

static bool cfg_apply(void)
{
    esp_err_t ret = data_pipeline_apply_config(s_cfg_odr, s_cfg_afs, s_cfg_gfs);
    if (ret != ESP_OK) {
        printf("ERR cfg apply failed: %s\r\n", esp_err_to_name(ret));
        return false;
    }
    return true;
}

/* Forward declaration (defined further down next to cfg_command). */
static bool cfg_parse_u32(const char *tok, uint32_t max, uint32_t *out);

/* Push the current Wi-Fi settings into the transport. When disabled we only
 * stop streaming; the parameters are still kept in NVS for next boot. */
static bool wifi_apply(void)
{
    if (!s_w_en) {
        wifi_udp_set_enable(false);
        return true;
    }
    wifi_udp_config_t wc = {
        .ssid         = s_w_ssid,
        .password     = s_w_pass,
        .target_ip    = s_w_ip,
        .target_port  = s_w_port,
        .batch_frames = s_w_batch,
    };
    esp_err_t ret = wifi_udp_apply_config(&wc);
    if (ret != ESP_OK) {
        printf("ERR wifi apply failed: %s\r\n", esp_err_to_name(ret));
        return false;
    }
    wifi_udp_set_enable(true);
    return true;
}

/* args is everything after "wifi ". Tokens are space separated:
 *   wifi ssid <name>
 *   wifi pass <password>          (may be empty for open networks)
 *   wifi ip <a.b.c.d>
 *   wifi port <1-65535>
 *   wifi batch <1-40>
 *   wifi enable <0|1>
 *   wifi save                     (persist to NVS)
 *   wifi reset                    (back to build defaults)
 */
static void wifi_command(const char *args)
{
    while (*args == ' ') args++;

    if (*args == '\0') {
        cfg_print();
        return;
    }

    char key[16] = {0};
    int consumed = 0;
    if (sscanf(args, "%15s%n", key, &consumed) != 1) {
        printf("ERR wifi: bad syntax\r\n");
        return;
    }
    const char *rest = args + consumed;
    while (*rest == ' ') rest++;

    /* Atomic push: wifi set ssid|pass|ip|port|batch|enable
     * All six fields in one command so the transport applies once, avoiding
     * repeated set_config() calls while STA is CONNECTING. '|' is the field
     * separator; password may be empty but may not contain '|'. */
    if (strcmp(key, "set") == 0) {
        char buf[256] = {0};
        strncpy(buf, rest, sizeof(buf) - 1);
        size_t bl = strlen(buf);
        while (bl > 0 && (buf[bl - 1] == '\r' || buf[bl - 1] == '\n')) {
            buf[--bl] = '\0';
        }
        char *f[6] = {0};
        int nf = 0;
        char *p = buf;
        f[nf++] = p;
        while (*p && nf < 6) {
            if (*p == '|') { *p = '\0'; f[nf++] = p + 1; }
            p++;
        }
        if (nf != 6) {
            printf("ERR wifi set: need ssid|pass|ip|port|batch|enable\r\n");
            return;
        }
        uint32_t port = 0, batch = 0, en = 0;
        bool ok = cfg_parse_u32(f[3], 65535, &port) &&
                  cfg_parse_u32(f[4], 40, &batch) &&
                  cfg_parse_u32(f[5], 1, &en) &&
                  port >= 1 && batch >= 1 && *f[0] != '\0';
        if (!ok) {
            printf("ERR wifi set: bad port/batch/enable or empty ssid\r\n");
            return;
        }
        snprintf(s_w_ssid, sizeof(s_w_ssid), "%s", f[0]);
        snprintf(s_w_pass, sizeof(s_w_pass), "%s", f[1]);
        snprintf(s_w_ip, sizeof(s_w_ip), "%s", f[2]);
        s_w_port = (uint16_t)port;
        s_w_batch = (uint16_t)batch;
        s_w_en = (en != 0);
        if (!wifi_apply()) return;
        esp_err_t ret = cfg_save_nvs();
        printf(ret == ESP_OK ? "OK wifi set applied\r\n" : "ERR wifi save: %s\r\n",
               esp_err_to_name(ret));
        cfg_print();
        return;
    }

    if (strcmp(key, "ssid") == 0 || strcmp(key, "pass") == 0 ||
        strcmp(key, "ip") == 0) {
        /* Empty password is valid for open networks; other keys need a value. */
        if (*rest == '\0' && strcmp(key, "pass") != 0) {
            printf("ERR wifi %s: value required\r\n", key);
            return;
        }
        /* Strip a trailing CR if the raw line sneaks in. */
        char tmp[64] = {0};
        strncpy(tmp, rest, sizeof(tmp) - 1);
        size_t tl = strlen(tmp);
        while (tl > 0 && (tmp[tl - 1] == '\r' || tmp[tl - 1] == '\n')) {
            tmp[--tl] = '\0';
        }
        if (strcmp(key, "ssid") == 0) {
            snprintf(s_w_ssid, sizeof(s_w_ssid), "%s", tmp);
        } else if (strcmp(key, "pass") == 0) {
            snprintf(s_w_pass, sizeof(s_w_pass), "%s", tmp);
        } else {
            snprintf(s_w_ip, sizeof(s_w_ip), "%s", tmp);
        }
    } else if (strcmp(key, "port") == 0 || strcmp(key, "batch") == 0 ||
               strcmp(key, "enable") == 0) {
        uint32_t v = 0;
        uint32_t max = (strcmp(key, "port") == 0) ? 65535
                     : (strcmp(key, "batch") == 0) ? 40 : 1;
        if (strcmp(key, "enable") == 0) max = 1;
        if (!cfg_parse_u32(rest, max, &v)) {
            printf("ERR wifi %s: expected integer 0-%u\r\n", key, (unsigned)max);
            return;
        }
        if ((strcmp(key, "port") == 0 || strcmp(key, "batch") == 0) && v == 0) {
            printf("ERR wifi %s: must be >= 1\r\n", key);
            return;
        }
        if (strcmp(key, "port") == 0)       s_w_port = (uint16_t)v;
        else if (strcmp(key, "batch") == 0) s_w_batch = (uint16_t)v;
        else                                s_w_en = (v != 0);
    } else if (strcmp(key, "save") == 0) {
        esp_err_t ret = cfg_save_nvs();
        printf(ret == ESP_OK ? "OK wifi saved\r\n" : "ERR wifi save: %s\r\n",
               esp_err_to_name(ret));
        return;
    } else if (strcmp(key, "reset") == 0) {
        cfg_load_defaults();
        cfg_save_nvs();
        printf("OK wifi reset to build defaults\r\n");
    } else {
        printf("ERR wifi: unknown key '%s'\r\n", key);
        return;
    }

    /* Apply immediately and persist, so a power cycle keeps the settings. */
    if (!wifi_apply()) {
        return;
    }
    esp_err_t ret = cfg_save_nvs();
    if (ret != ESP_OK) {
        printf("ERR wifi save: %s\r\n", esp_err_to_name(ret));
    }
    printf("OK wifi applied\r\n");
    cfg_print();
}

static bool cfg_parse_u32(const char *tok, uint32_t max, uint32_t *out)
{
    if (!tok || *tok == '\0') {
        return false;
    }
    char *end = NULL;
    unsigned long v = strtoul(tok, &end, 10);
    if (end == tok || *end != '\0' || v > max) {
        return false;
    }
    *out = (uint32_t)v;
    return true;
}

/* args is everything after "cfg ". */
static void cfg_command(const char *args)
{
    while (*args == ' ') {
        args++;
    }

    if (*args == '\0') {
        cfg_print();
        return;
    }

    char key[16] = {0};
    int consumed = 0;
    if (sscanf(args, "%15s%n", key, &consumed) != 1) {
        printf("ERR cfg: bad syntax\r\n");
        return;
    }
    const char *rest = args + consumed;
    while (*rest == ' ') {
        rest++;
    }

    if (strcmp(key, "set") == 0) {
        /* cfg set <odr> <accfs> <gyrfs> -- change all three in one go */
        char a[16] = {0}, b[16] = {0}, c[16] = {0};
        if (sscanf(rest, "%15s %15s %15s", a, b, c) != 3) {
            printf("ERR cfg set: expected <odr> <accfs> <gyrfs>\r\n");
            return;
        }
        uint32_t odr = 0, afs = 0, gfs = 0;
        if (!cfg_parse_u32(a, 65535, &odr) || !cfg_parse_u32(b, 255, &afs) ||
            !cfg_parse_u32(c, 65535, &gfs)) {
            printf("ERR cfg set: values must be non-negative integers\r\n");
            return;
        }
        uint16_t keep_odr = s_cfg_odr, keep_gfs = s_cfg_gfs;
        uint8_t  keep_afs = s_cfg_afs;
        s_cfg_odr = (uint16_t)odr;
        s_cfg_afs = (uint8_t)afs;
        s_cfg_gfs = (uint16_t)gfs;
        if (!cfg_apply()) {
            /* Sensor rejected it (bad step): restore the previous values. */
            s_cfg_odr = keep_odr;
            s_cfg_afs = keep_afs;
            s_cfg_gfs = keep_gfs;
            return;
        }
    } else if (strcmp(key, "odr") == 0 || strcmp(key, "accfs") == 0 ||
               strcmp(key, "gyrfs") == 0) {
        uint32_t v = 0;
        if (!cfg_parse_u32(rest, 65535, &v)) {
            printf("ERR cfg %s: expected a non-negative integer\r\n", key);
            return;
        }
        uint16_t keep_odr = s_cfg_odr, keep_gfs = s_cfg_gfs;
        uint8_t  keep_afs = s_cfg_afs;
        if (strcmp(key, "odr") == 0) {
            s_cfg_odr = (uint16_t)v;
        } else if (strcmp(key, "accfs") == 0) {
            if (v > 255) {
                printf("ERR cfg accfs: out of range\r\n");
                return;
            }
            s_cfg_afs = (uint8_t)v;
        } else {
            s_cfg_gfs = (uint16_t)v;
        }
        if (!cfg_apply()) {
            s_cfg_odr = keep_odr;
            s_cfg_afs = keep_afs;
            s_cfg_gfs = keep_gfs;
            return;
        }
    } else if (strcmp(key, "save") == 0) {
        esp_err_t ret = cfg_save_nvs();
        printf(ret == ESP_OK ? "OK cfg saved\r\n" : "ERR cfg save: %s\r\n",
               esp_err_to_name(ret));
        return;
    } else if (strcmp(key, "reset") == 0) {
        cfg_reset_nvs();
        if (!cfg_apply()) {
            return;
        }
        printf("OK cfg reset to build defaults\r\n");
        cfg_print();
        return;
    } else {
        printf("ERR cfg: unknown key '%s'\r\n", key);
        return;
    }

    esp_err_t ret = cfg_save_nvs();
    if (ret != ESP_OK) {
        printf("ERR cfg save: %s\r\n", esp_err_to_name(ret));
    }
    printf("OK cfg applied\r\n");
    cfg_print();
}

static lsm6ds_model_t get_configured_imu_model(void)
{
#if defined(CONFIG_IMU_CHIP_LSM6DS3)
    return LSM6DS_MODEL_DS3;
#elif defined(CONFIG_IMU_CHIP_LSM6DSV)
    return LSM6DS_MODEL_DSV;
#else
    return LSM6DS_MODEL_DSO;
#endif
}

static void print_help(void)
{
    printf("\n=== ESP32-S3 IMU DAQ Console ===\n"
           "  start [filename]       Start local Flash recording\n"
           "  stop                   Stop local Flash recording\n"
           "  stream usb on|off      Toggle USB binary streaming\n"
           "  stream wifi on|off     Toggle Wi-Fi UDP streaming\n"
           "  cfg                    Show the live sensor configuration\n"
           "  cfg odr <hz>           Sample rate: 104/208/416/833/1666/3332/6664\n"
           "  cfg accfs <g>          Accel range: 2/4/8/16\n"
           "  cfg gyrfs <dps>        Gyro range: 250/500/1000/2000\n"
           "  cfg set <odr> <accfs> <gyrfs>   Set all three in one command\n"
           "  cfg reset              Restore the build-time defaults\n"
           "  wifi                   Show Wi-Fi UDP configuration\n"
           "  wifi set a|b|c|p|n|e   Set all: ssid|pass|ip|port|batch|enable\n"
           "  wifi ssid <name>       Set SSID\n"
           "  wifi pass <password>   Set password\n"
           "  wifi ip <a.b.c.d>      UDP target host IP\n"
           "  wifi port <1-65535>    UDP target port\n"
           "  wifi batch <1-40>      Frames per datagram\n"
           "  wifi enable <0|1>      Turn Wi-Fi UDP streaming on/off\n"
           "  wifi save / reset      Persist / restore defaults\n"
           "  ls                     List stored files\n"
           "  rm <filename>          Remove stored file\n"
           "  dump <filename>        Dump binary file to stdout\n"
           "  status                 Show pipeline statistics\n"
           "  ver                    Show firmware version and build time\n"
           "  help                   Show this help\n"
           "\n"
           "cfg changes take effect immediately and are stored in NVS,\n"
           "so no rebuild and no reflash is needed.\n\n");
}

static void handle_command(char *line)
{
    /* Strip trailing newline/CR */
    size_t len = strlen(line);
    while (len > 0 && (line[len - 1] == '\n' || line[len - 1] == '\r')) {
        line[--len] = '\0';
    }
    if (len == 0) {
        return;
    }

    if (strncmp(line, "start", 5) == 0) {
        const char *fname = (len > 6 && line[5] == ' ') ? &line[6] : NULL;
        flash_logger_start_recording(fname);
    } else if (strcmp(line, "stop") == 0) {
        flash_logger_stop_recording();
    } else if (strcmp(line, "stream usb on") == 0) {
        usb_stream_set_enable(true);
        printf("USB stream ON\n");
    } else if (strcmp(line, "stream usb off") == 0) {
        usb_stream_set_enable(false);
        printf("USB stream OFF\n");
    } else if (strcmp(line, "stream wifi on") == 0) {
        wifi_udp_set_enable(true);
        printf("Wi-Fi UDP stream ON\n");
    } else if (strcmp(line, "stream wifi off") == 0) {
        wifi_udp_set_enable(false);
        printf("Wi-Fi UDP stream OFF\n");
    } else if (strncmp(line, "cfg", 3) == 0 &&
               (len == 3 || line[3] == ' ')) {
        cfg_command(&line[3]);
    } else if (strncmp(line, "wifi", 4) == 0 &&
               (len == 4 || line[4] == ' ')) {
        wifi_command(&line[4]);
    } else if (strcmp(line, "ls") == 0) {
        flash_logger_list_files();
    } else if (strncmp(line, "rm ", 3) == 0) {
        flash_logger_remove_file(&line[3]);
    } else if (strncmp(line, "dump ", 5) == 0) {
        flash_logger_dump_file(&line[5]);
    } else if (strcmp(line, "status") == 0) {
        data_pipeline_stats_t st;
        data_pipeline_get_stats(&st);
        printf("Samples=%lu | USB=%s(drop=%lu) | WiFi=%s(conn=%d,drop=%lu) | Rec=%s(drop=%lu)\n",
               (unsigned long)st.total_samples,
               st.usb_stream_enabled ? "ON" : "OFF", (unsigned long)st.usb_drops,
               st.wifi_stream_enabled ? "ON" : "OFF", wifi_udp_is_connected(), (unsigned long)st.wifi_drops,
               st.storage_enabled ? "ON" : "OFF", (unsigned long)st.storage_drops);
    } else if (strcmp(line, "ver") == 0) {
        fw_print();
    } else if (strcmp(line, "help") == 0) {
        print_help();
    } else {
        printf("Unknown command: '%s' (type 'help')\n", line);
    }
}

static void cmd_console_task(void *arg)
{
    char line[128];
    print_help();
    while (1) {
        if (fgets(line, sizeof(line), stdin) != NULL) {
            handle_command(line);
        } else {
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "Starting ESP32-S3 6-Axis IMU DAQ");
    fw_print();

    /* 1. NVS & Network base */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    /* Stored config wins over the build-time defaults. */
    cfg_load_nvs();

    /* 2. LSM6DS SPI IMU init */
    lsm6ds_config_t imu_cfg = {
        .spi_host     = SPI2_HOST,
        .mosi_gpio    = CONFIG_IMU_SPI_MOSI_GPIO,
        .miso_gpio    = CONFIG_IMU_SPI_MISO_GPIO,
        .sclk_gpio    = CONFIG_IMU_SPI_SCLK_GPIO,
        .cs_gpio      = CONFIG_IMU_SPI_CS_GPIO,
        .int1_gpio    = CONFIG_IMU_INT1_GPIO,
        .spi_clock_hz = CONFIG_IMU_SPI_CLOCK_MHZ * 1000 * 1000,
        .model        = get_configured_imu_model(),
        .odr_hz       = s_cfg_odr,
        .accel_fs_g   = s_cfg_afs,
        .gyro_fs_dps  = s_cfg_gfs,
    };

    lsm6ds_handle_t imu = NULL;
    ESP_ERROR_CHECK(lsm6ds_init(&imu_cfg, &imu));

    /* 3. Data pipeline (Core 1) */
    bool use_drdy = (CONFIG_IMU_INT1_GPIO >= 0);
    ESP_ERROR_CHECK(data_pipeline_init(imu, s_cfg_odr, use_drdy));
    ESP_ERROR_CHECK(data_pipeline_start());

    /* 4. Local Flash LittleFS storage (Core 0) */
    ESP_ERROR_CHECK(flash_logger_init(CONFIG_IMU_STORAGE_MOUNT_POINT, CONFIG_IMU_STORAGE_FLUSH_BYTES));

    /* 5. Real-time USB stream (Core 0) */
#ifdef CONFIG_IMU_USB_STREAM_DEFAULT_ON
    ESP_ERROR_CHECK(usb_stream_start(true));
#else
    ESP_ERROR_CHECK(usb_stream_start(false));
#endif

    /* 6. Real-time Wi-Fi UDP stream (Core 0).
     * WiFi support is compiled in when CONFIG_IMU_WIFI_ENABLE was set at build
     * time; whether it actually starts is a runtime (NVS) decision pushed from
     * the host with `wifi enable 1`, so no reflash is needed to turn it on. */
#ifdef CONFIG_IMU_WIFI_ENABLE
    wifi_apply();
#endif

    /* 7. Console command task (Core 0) */
    xTaskCreatePinnedToCore(cmd_console_task, "cmd_console", 4096, NULL, 3, NULL, 0);
}
