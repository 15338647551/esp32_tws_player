/* TWS 蓝牙耳机自动连接 + 网络 MP3 播放 + 网页控制面板
 * ESP32-WROOM-32E / 经典 ESP32 / 无 PSRAM
 * 自己实现 Bluedroid A2DP Source；配网页（WiFi 配置 / 扫耳机 / 搜歌加歌单）
 */
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/timers.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "esp_system.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_bt_device.h"
#include "esp_gap_bt_api.h"
#include "esp_a2dp_api.h"
#include "esp_avrc_api.h"
#include "esp_http_server.h"
#include "esp_http_client.h"
#include "esp_crt_bundle.h"
#include "esp_sntp.h"
#include <time.h>
#include <sys/time.h>
#include "cJSON.h"
#include "sdkconfig.h"

#include "audio_element.h"
#include "audio_pipeline.h"
#include "audio_common.h"
#include "raw_stream.h"
#include "http_stream.h"
#include "mp3_decoder.h"
#include "html.h"

static const char *TAG = "TWS";

#ifndef CONFIG_TWS_WIFI_SSID
#define CONFIG_TWS_WIFI_SSID ""
#endif
#ifndef CONFIG_TWS_WIFI_PASS
#define CONFIG_TWS_WIFI_PASS ""
#endif
#ifndef CONFIG_TWS_STREAM_URL
#define CONFIG_TWS_STREAM_URL "https://dl.espressif.com/dl/audio/ff-16b-2c-44100hz.mp3"
#endif
#ifndef CONFIG_TWS_TARGET_NAME
#define CONFIG_TWS_TARGET_NAME ""
#endif
#define TWS_NAME     CONFIG_TWS_TARGET_NAME
#define LOCAL_BT_NAME "ESP-TWS-PLAYER"
#define AP_SSID "ESP-TWS-Setup"

#define RECONNECT_DELAY_MS   3000
#define MAX_CONNECT_FAIL     3
#define API_BASE "https://music-api.gdstudio.xyz/api.php"
#define MAX_PL 24
#define MAX_SCAN 10

/* ==== 状态 ==== */
static esp_bd_addr_t s_peer_bda;
static volatile bool s_peer_bda_valid = false;
static char s_peer_name[32];
static volatile bool s_bt_conn = false;
static volatile bool s_audio_started = false;
static volatile bool s_wifi_ok = false;
static volatile bool s_start_pipeline_req = false;
static volatile bool s_stop_pipeline_req = false;
static volatile bool s_check_ack_ok = false;
static volatile int  s_conn_fail_cnt = 0;
static volatile bool s_discovering = false;
static volatile bool s_connecting = false;
static volatile uint32_t s_connect_try_ts = 0;

static char s_ip[16];
static char s_wifi_ssid[33];
static char s_wifi_pass[65];

/* 播放 */
static char s_cur_url[600];
static char s_cur_title[96];
static volatile bool s_want_play = false;

/* 暂停/续播 + 切歌 */
static volatile bool s_paused = false;
static volatile int  s_track_cmd = 0;      /* +1 下一首, -1 上一首, 0 无 */
static volatile int  s_cur_idx = -1;       /* 当前歌单序号，-1 表示直链/默认 */
static volatile bool s_pend_req = false;
static char s_pend_url[600];
static char s_pend_title[96];
static volatile int  s_pend_idx = -1;
static volatile bool s_avrc_ok = false;

/* 播放管线 */
static audio_pipeline_handle_t s_pipeline;
static audio_element_handle_t s_http, s_mp3, s_raw;
static volatile bool s_pipeline_running = false;
static volatile bool s_pipeline_ready = false;

/* 搜索扫描结果 */
typedef struct {
    char bda[18];
    char name[32];
} bt_dev_t;
static bt_dev_t s_scan[MAX_SCAN];
static volatile int s_scan_cnt = 0;

/* 歌单 */
typedef struct {
    char source[12];
    char id[40];
    char name[96];
    char artist[64];
} pl_item_t;
static pl_item_t s_pl[MAX_PL];
static volatile int s_pl_cnt = 0;

static TimerHandle_t s_reconnect_timer;

/* 前置声明 */
static char *http_get_alloc(const char *url, int *out_len);
static bool start_playing(const char *url, const char *title);

static char *bda2str(const uint8_t *bda, char *str, size_t size)
{
    if (!bda || !str || size < 18) return NULL;
    snprintf(str, size, "%02x:%02x:%02x:%02x:%02x:%02x", bda[0], bda[1], bda[2], bda[3], bda[4], bda[5]);
    return str;
}

/* ============ NVS ============ */
static void nvs_load_peer(void)
{
    nvs_handle_t h;
    size_t len = 6;
    if (nvs_open("bt_tws", NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_blob(h, "peer_bda", s_peer_bda, &len) == ESP_OK && len == 6) {
            s_peer_bda_valid = true;
            len = sizeof(s_peer_name);
            if (nvs_get_str(h, "peer_name", s_peer_name, &len) != ESP_OK) s_peer_name[0] = 0;
            char b[18];
            ESP_LOGI(TAG, "从NVS读回上次耳机 %s %s", bda2str(s_peer_bda, b, sizeof(b)), s_peer_name);
        }
        nvs_close(h);
    }
}

static void nvs_save_peer(const uint8_t *bda, const char *name)
{
    nvs_handle_t h;
    if (nvs_open("bt_tws", NVS_READWRITE, &h) == ESP_OK) {
        if (nvs_set_blob(h, "peer_bda", bda, 6) == ESP_OK) {
            if (name && name[0]) nvs_set_str(h, "peer_name", name);
            nvs_commit(h);
            ESP_LOGI(TAG, "配对信息已存NVS");
        }
        nvs_close(h);
    }
}

static void nvs_clear_peer(void)
{
    nvs_handle_t h;
    if (nvs_open("bt_tws", NVS_READWRITE, &h) == ESP_OK) {
        nvs_erase_all(h);
        nvs_commit(h);
        nvs_close(h);
    }
}

static void nvs_load_wifi(void)
{
    nvs_handle_t h;
    size_t len = sizeof(s_wifi_ssid);
    if (nvs_open("sys", NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_str(h, "ssid", s_wifi_ssid, &len) != ESP_OK) s_wifi_ssid[0] = 0;
        len = sizeof(s_wifi_pass);
        if (nvs_get_str(h, "pass", s_wifi_pass, &len) != ESP_OK) s_wifi_pass[0] = 0;
        nvs_close(h);
    }
    if (!s_wifi_ssid[0] && strlen(CONFIG_TWS_WIFI_SSID) > 0) {
        strncpy(s_wifi_ssid, CONFIG_TWS_WIFI_SSID, sizeof(s_wifi_ssid) - 1);
        strncpy(s_wifi_pass, CONFIG_TWS_WIFI_PASS, sizeof(s_wifi_pass) - 1);
    }
}

static void nvs_save_wifi(void)
{
    nvs_handle_t h;
    if (nvs_open("sys", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_str(h, "ssid", s_wifi_ssid);
        nvs_set_str(h, "pass", s_wifi_pass);
        nvs_commit(h);
        nvs_close(h);
    }
}

static void nvs_load_pl(void)
{
    nvs_handle_t h;
    if (nvs_open("pl", NVS_READONLY, &h) == ESP_OK) {
        uint8_t c = 0;
        if (nvs_get_u8(h, "cnt", &c) == ESP_OK && c <= MAX_PL) {
            s_pl_cnt = 0;
            for (int i = 0; i < c; i++) {
                char k[8];
                snprintf(k, sizeof(k), "p%d", i);
                size_t sz = sizeof(pl_item_t);
                if (nvs_get_blob(h, k, &s_pl[i], &sz) == ESP_OK && sz == sizeof(pl_item_t)) s_pl_cnt++;
            }
        }
        nvs_close(h);
    }
}

static void nvs_save_pl(void)
{
    nvs_handle_t h;
    if (nvs_open("pl", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "cnt", (uint8_t)s_pl_cnt);
        for (int i = 0; i < s_pl_cnt; i++) {
            char k[16];
            snprintf(k, sizeof(k), "p%d", i);
            nvs_set_blob(h, k, &s_pl[i], sizeof(pl_item_t));
        }
        nvs_commit(h);
        nvs_close(h);
    }
}

/* ============ Wi-Fi ============ */
static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        s_wifi_ok = false;
        if (s_wifi_ssid[0]) {
            ESP_LOGW(TAG, "wifi断开，重连中...");
            esp_wifi_connect();
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = (ip_event_got_ip_t *)data;
        snprintf(s_ip, sizeof(s_ip), IPSTR, IP2STR(&e->ip_info.ip));
        ESP_LOGI(TAG, "拿到IP: %s  http://%s/", s_ip, s_ip);
        s_wifi_ok = true;
        /* 对时：TLS 校验证书要正确时间，不然 https 拉流直接失败 */
        static bool sntp_started = false;
        if (!sntp_started) {
            sntp_started = true;
            setenv("TZ", "CST-8", 1);
            tzset();
            esp_sntp_setoperatingmode(ESP_SNTP_OPMODE_POLL);
            esp_sntp_setservername(0, "ntp.aliyun.com");
            esp_sntp_init();
            ESP_LOGI(TAG, "SNTP已启动");
        }
    }
}

static void wifi_apply_sta(void)
{
    wifi_config_t wc = {0};
    strncpy((char *)wc.sta.ssid, s_wifi_ssid, sizeof(wc.sta.ssid) - 1);
    strncpy((char *)wc.sta.password, s_wifi_pass, sizeof(wc.sta.password) - 1);
    wc.sta.threshold.authmode = WIFI_AUTH_OPEN;
    esp_wifi_disconnect();
    esp_wifi_set_config(WIFI_IF_STA, &wc);
    if (s_wifi_ssid[0]) esp_wifi_connect();
}

static void wifi_start(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();
    esp_netif_create_default_wifi_ap();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event_handler, NULL));

    wifi_config_t ap = {0};
    strncpy((char *)ap.ap.ssid, AP_SSID, sizeof(ap.ap.ssid) - 1);
    ap.ap.ssid_len = strlen(AP_SSID);
    ap.ap.channel = 0;
    ap.ap.max_connection = 2;
    ap.ap.authmode = WIFI_AUTH_OPEN;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap));
    ESP_ERROR_CHECK(esp_wifi_start());

    wifi_apply_sta();
    ESP_LOGI(TAG, "wifi启动，sta ssid=%s，配网热点 %s", s_wifi_ssid, AP_SSID);
}

/* ============ 播放管线（只在 player_task 里调） ============ */
static void pipeline_build(void)
{
    if (s_pipeline_ready) return;

    raw_stream_cfg_t raw_cfg = RAW_STREAM_CFG_DEFAULT();
    raw_cfg.type = AUDIO_STREAM_READER;
    raw_cfg.out_rb_size = 2 * 1024;
    s_raw = raw_stream_init(&raw_cfg);

    http_stream_cfg_t http_cfg = HTTP_STREAM_CFG_DEFAULT();
    http_cfg.stack_in_ext = false;
    http_cfg.out_rb_size = 8 * 1024;
    http_cfg.task_stack = 6 * 1024;
    http_cfg.crt_bundle_attach = esp_crt_bundle_attach;
    s_http = http_stream_init(&http_cfg);

    mp3_decoder_cfg_t mp3_cfg = DEFAULT_MP3_DECODER_CONFIG();
    mp3_cfg.stack_in_ext = false;
    mp3_cfg.out_rb_size = 8 * 1024;
    s_mp3 = mp3_decoder_init(&mp3_cfg);

    audio_pipeline_cfg_t pcfg = DEFAULT_AUDIO_PIPELINE_CONFIG();
    s_pipeline = audio_pipeline_init(&pcfg);
    if (!s_raw || !s_http || !s_mp3 || !s_pipeline) {
        ESP_LOGE(TAG, "内存不够，管线建不起来");
        return;
    }
    audio_pipeline_register(s_pipeline, s_http, "http");
    audio_pipeline_register(s_pipeline, s_mp3, "mp3");
    audio_pipeline_register(s_pipeline, s_raw, "raw");
    const char *tags[3] = {"http", "mp3", "raw"};
    audio_pipeline_link(s_pipeline, tags, 3);
    audio_element_set_input_timeout(s_raw, pdMS_TO_TICKS(50));
    /* 把 mp3 输出环加大，给蓝牙回调留余量 */
    s_pipeline_ready = true;
    ESP_LOGI(TAG, "管线就绪 heap=%u", (unsigned)esp_get_free_heap_size());
}

static void pipeline_start(void)
{
    if (s_pipeline_running) return;
    pipeline_build();
    if (!s_pipeline_ready) return;
    ESP_LOGI(TAG, "开始拉流: %s (%s)", s_cur_url, s_cur_title);
    audio_element_set_uri(s_http, s_cur_url);
    audio_pipeline_run(s_pipeline);
    s_pipeline_running = true;
}

static void pipeline_stop(void)
{
    if (!s_pipeline_running) return;
    ESP_LOGI(TAG, "停止拉流");
    s_pipeline_running = false;
    audio_pipeline_stop(s_pipeline);
    audio_pipeline_wait_for_stop(s_pipeline);
    audio_pipeline_terminate(s_pipeline);
    audio_pipeline_reset_ringbuffer(s_pipeline);
    audio_pipeline_reset_elements(s_pipeline);
}

static volatile uint32_t s_underflow_cnt = 0;

/* ============ A2DP 数据回调 ============ */
static int32_t a2d_source_data_cb(uint8_t *data, int32_t len)
{
    if (len <= 0 || data == NULL) return 0;
    if (!s_raw || !s_pipeline_running || !s_audio_started || s_paused) {
        memset(data, 0, (size_t)len);
        return len;
    }

    int got = 0;
    while (got < len) {
        int r = raw_stream_read(s_raw, (char *)data + got, len - got);
        if (r <= 0) break;
        got += r;
    }
    if (got < len) {
        /* 数据没跟上：补静音，绝不返回短包，不然蓝牙协议栈一直刷 UNDERFLOW */
        memset(data + got, 0, (size_t)(len - got));
        if ((s_underflow_cnt++ % 200) == 0) {
            ESP_LOGW(TAG, "欠载，补静音 %d/%d 次=%u", got, (int)len, (unsigned)s_underflow_cnt);
        }
    }
    return len;
}

/* ============ AVRCP 耳机按键（TG 角色） ============ */
static void notify_play_status(void)
{
    esp_avrc_rn_param_t rn = {0};
    rn.playback = s_paused ? ESP_AVRC_PLAYBACK_PAUSED
                  : (s_pipeline_running ? ESP_AVRC_PLAYBACK_PLAYING : ESP_AVRC_PLAYBACK_STOPPED);
    esp_avrc_tg_send_rn_rsp(ESP_AVRC_RN_PLAY_STATUS_CHANGE, ESP_AVRC_RN_RSP_CHANGED, &rn);
}

static void avrc_tg_cb(esp_avrc_tg_cb_event_t event, esp_avrc_tg_cb_param_t *param)
{
    switch (event) {
    case ESP_AVRC_TG_CONNECTION_STATE_EVT:
        ESP_LOGI(TAG, "AVRCP连接=%d", param->conn_stat.connected);
        s_avrc_ok = param->conn_stat.connected;
        break;
    case ESP_AVRC_TG_PASSTHROUGH_CMD_EVT: {
        uint8_t kc = param->psth_cmd.key_code;
        bool press = (param->psth_cmd.key_state == ESP_AVRC_PT_CMD_STATE_PRESSED);
        ESP_LOGI(TAG, "耳机按键 0x%02x %s", kc, press ? "按下" : "抬起");
        if (!press) break;
        if (kc == ESP_AVRC_PT_CMD_PLAY) {
            s_paused = false;
        } else if (kc == ESP_AVRC_PT_CMD_PAUSE || kc == ESP_AVRC_PT_CMD_STOP) {
            s_paused = true;
        } else if (kc == ESP_AVRC_PT_CMD_FORWARD) {
            s_track_cmd = 1;
        } else if (kc == ESP_AVRC_PT_CMD_BACKWARD) {
            s_track_cmd = -1;
        }
        notify_play_status();
        break;
    }
    case ESP_AVRC_TG_REGISTER_NOTIFICATION_EVT: {
        esp_avrc_rn_param_t rn = {0};
        rn.playback = s_paused ? ESP_AVRC_PLAYBACK_PAUSED
                      : (s_pipeline_running ? ESP_AVRC_PLAYBACK_PLAYING : ESP_AVRC_PLAYBACK_STOPPED);
        esp_avrc_tg_send_rn_rsp((esp_avrc_rn_event_ids_t)param->reg_ntf.event_id, ESP_AVRC_RN_RSP_INTERIM, &rn);
        ESP_LOGI(TAG, "耳机注册通知 evt=0x%02x", param->reg_ntf.event_id);
        break;
    }
    case ESP_AVRC_TG_SET_ABSOLUTE_VOLUME_CMD_EVT:
        ESP_LOGI(TAG, "耳机调音量 %d", param->set_abs_vol.volume);
        break;
    case ESP_AVRC_TG_PROF_STATE_EVT:
        ESP_LOGI(TAG, "AVRCP TG 状态=%d", param->avrc_tg_init_stat.state);
        break;
    default:
        break;
    }
}

/* ============ A2DP 回调 ============ */
static void a2d_cb(esp_a2d_cb_event_t event, esp_a2d_cb_param_t *param)
{
    char b[18];
    switch (event) {
    case ESP_A2D_CONNECTION_STATE_EVT: {
        esp_a2d_connection_state_t st = param->conn_stat.state;
        ESP_LOGI(TAG, "A2DP连接状态=%d bda=%s", st, bda2str(param->conn_stat.remote_bda, b, sizeof(b)));
        if (st == ESP_A2D_CONNECTION_STATE_CONNECTED) {
            s_bt_conn = true;
            s_connecting = false;
            s_conn_fail_cnt = 0;
            s_audio_started = false;
            s_check_ack_ok = false;
            memcpy(s_peer_bda, param->conn_stat.remote_bda, 6);
            s_peer_bda_valid = true;
            ESP_LOGI(TAG, "A2DP连上了 mtu=%d", param->conn_stat.audio_mtu);
        } else if (st == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
            s_bt_conn = false;
            s_connecting = false;
            s_audio_started = false;
            s_stop_pipeline_req = true;
            s_conn_fail_cnt++;
            if (s_conn_fail_cnt >= MAX_CONNECT_FAIL) {
                ESP_LOGW(TAG, "连%s失败%d次，清掉旧记录重新扫描", bda2str(s_peer_bda, b, sizeof(b)), s_conn_fail_cnt);
                s_peer_bda_valid = false;
                s_conn_fail_cnt = 0;
                s_discovering = false;
                xTimerStart(s_reconnect_timer, 0);
            } else if (s_peer_bda_valid) {
                ESP_LOGI(TAG, "A2DP断开，%dms后重连", RECONNECT_DELAY_MS);
                xTimerStart(s_reconnect_timer, 0);
            }
        }
        break;
    }
    case ESP_A2D_AUDIO_STATE_EVT:
        ESP_LOGI(TAG, "A2DP音频状态=%d", param->audio_stat.state);
        if (param->audio_stat.state == ESP_A2D_AUDIO_STATE_STARTED) {
            s_audio_started = true;
            s_start_pipeline_req = true;
        } else {
            s_audio_started = false;
            s_stop_pipeline_req = true;
        }
        break;
    case ESP_A2D_MEDIA_CTRL_ACK_EVT:
        ESP_LOGI(TAG, "媒体控制回应 cmd=%d status=%d",
                 param->media_ctrl_stat.cmd, param->media_ctrl_stat.status);
        if (param->media_ctrl_stat.cmd == ESP_A2D_MEDIA_CTRL_CHECK_SRC_RDY &&
            param->media_ctrl_stat.status == ESP_A2D_MEDIA_CTRL_ACK_SUCCESS) {
            s_check_ack_ok = true;
        }
        break;
    case ESP_A2D_PROF_STATE_EVT:
        ESP_LOGI(TAG, "A2DP profile状态=%d", param->a2d_prof_stat.init_state);
        break;
    default:
        break;
    }
}

/* ============ GAP 回调 ============ */
static bool get_name_from_eir(uint8_t *eir, char *out, size_t outlen)
{
    uint8_t len = 0;
    uint8_t *name = NULL;
    if (!eir) return false;
    name = esp_bt_gap_resolve_eir_data(eir, ESP_BT_EIR_TYPE_CMPL_LOCAL_NAME, &len);
    if (!name) name = esp_bt_gap_resolve_eir_data(eir, ESP_BT_EIR_TYPE_SHORT_LOCAL_NAME, &len);
    if (!name || len == 0) return false;
    if (len >= outlen) len = outlen - 1;
    memcpy(out, name, len);
    out[len] = 0;
    return true;
}

static bool name_matches(const char *name)
{
    if (strlen(TWS_NAME) == 0) return true;
    return strstr(name, TWS_NAME) != NULL;
}

static void scan_add(const uint8_t *bda, const char *name, uint32_t cod)
{
    char b[18];
    bda2str(bda, b, sizeof(b));
    for (int i = 0; i < s_scan_cnt; i++) {
        if (strcmp(s_scan[i].bda, b) == 0) {
            if (name && name[0] && !s_scan[i].name[0]) strncpy(s_scan[i].name, name, sizeof(s_scan[i].name) - 1);
            return;
        }
    }
    if (s_scan_cnt >= MAX_SCAN) return;
    if (!(esp_bt_gap_get_cod_srvc(cod) & ESP_BT_COD_SRVC_RENDERING)) return;
    strncpy(s_scan[s_scan_cnt].bda, b, 17);
    s_scan[s_scan_cnt].bda[17] = 0;
    strncpy(s_scan[s_scan_cnt].name, name ? name : "", sizeof(s_scan[s_scan_cnt].name) - 1);
    s_scan_cnt++;
}

static void gap_cb(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param)
{
    char b[18];
    switch (event) {
    case ESP_BT_GAP_DISC_RES_EVT: {
        uint32_t cod = 0;
        char name[ESP_BT_GAP_MAX_BDNAME_LEN + 1] = {0};
        for (int i = 0; i < param->disc_res.num_prop; i++) {
            esp_bt_gap_dev_prop_t *prop = param->disc_res.prop + i;
            if (prop->type == ESP_BT_GAP_DEV_PROP_COD) cod = *(uint32_t *)(prop->val);
            else if (prop->type == ESP_BT_GAP_DEV_PROP_EIR) get_name_from_eir((uint8_t *)prop->val, name, sizeof(name));
            else if (prop->type == ESP_BT_GAP_DEV_PROP_BDNAME) {
                int l = prop->len; if (l >= (int)sizeof(name)) l = sizeof(name) - 1;
                memcpy(name, prop->val, l); name[l] = 0;
            }
        }
        ESP_LOGI(TAG, "扫到: %s cod=0x%08" PRIx32 " name=%s", bda2str(param->disc_res.bda, b, sizeof(b)), cod, name);
        if (esp_bt_gap_is_valid_cod(cod)) scan_add(param->disc_res.bda, name, cod);
        if (s_peer_bda_valid || s_bt_conn || s_connecting) return;
        if (!esp_bt_gap_is_valid_cod(cod)) return;
        if (!(esp_bt_gap_get_cod_srvc(cod) & ESP_BT_COD_SRVC_RENDERING)) return;
        if (!name_matches(name)) return;
        ESP_LOGI(TAG, "选中: %s (%s)，发起连接", name, bda2str(param->disc_res.bda, b, sizeof(b)));
        esp_bt_gap_cancel_discovery();
        memcpy(s_peer_bda, param->disc_res.bda, 6);
        strncpy(s_peer_name, name, sizeof(s_peer_name) - 1);
        s_peer_name[sizeof(s_peer_name) - 1] = 0;
        s_peer_bda_valid = true;
        s_connecting = true;
        s_connect_try_ts = xTaskGetTickCount();
        esp_a2d_source_connect(s_peer_bda);
        break;
    }
    case ESP_BT_GAP_DISC_STATE_CHANGED_EVT:
        ESP_LOGI(TAG, "扫描状态=%d", param->disc_st_chg.state);
        if (param->disc_st_chg.state == ESP_BT_GAP_DISCOVERY_STOPPED) {
            s_discovering = false;
            if (!s_peer_bda_valid && !s_bt_conn && !s_connecting) {
                xTimerStart(s_reconnect_timer, 0);
            }
        }
        break;
    case ESP_BT_GAP_AUTH_CMPL_EVT:
        ESP_LOGI(TAG, "配对完成 stat=%d name=%s", param->auth_cmpl.stat, param->auth_cmpl.device_name);
        if (param->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS) {
            nvs_save_peer(param->auth_cmpl.bda, (const char *)param->auth_cmpl.device_name);
        }
        break;
    case ESP_BT_GAP_PIN_REQ_EVT: {
        ESP_LOGI(TAG, "PIN请求 min16=%d -> 回1234", param->pin_req.min_16_digit);
        esp_bt_pin_code_t pin;
        if (param->pin_req.min_16_digit) {
            memset(pin, 0, 16);
            esp_bt_gap_pin_reply(param->pin_req.bda, true, 16, pin);
        } else {
            memcpy(pin, "1234", 4);
            esp_bt_gap_pin_reply(param->pin_req.bda, true, 4, pin);
        }
        break;
    }
    case ESP_BT_GAP_CFM_REQ_EVT:
        ESP_LOGI(TAG, "SSP确认 num=%06" PRIu32 " -> 同意", param->cfm_req.num_val);
        esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, true);
        break;
    case ESP_BT_GAP_KEY_NOTIF_EVT:
        ESP_LOGI(TAG, "SSP配对码=%06" PRIu32, param->key_notif.passkey);
        break;
    case ESP_BT_GAP_KEY_REQ_EVT:
        ESP_LOGI(TAG, "SSP要配对码 -> 回000000");
        esp_bt_gap_ssp_passkey_reply(param->key_req.bda, true, 0);
        break;
    default:
        break;
    }
}

/* ============ 重连/扫描定时器 ============ */
static void reconnect_cb(TimerHandle_t t)
{
    if (s_bt_conn) return;
    if (s_peer_bda_valid) {
        char b[18];
        ESP_LOGI(TAG, "重连 -> %s", bda2str(s_peer_bda, b, sizeof(b)));
        s_connecting = true;
        s_connect_try_ts = xTaskGetTickCount();
        esp_a2d_source_connect(s_peer_bda);
    } else if (!s_discovering) {
        s_discovering = true;
        ESP_LOGI(TAG, "开始扫描耳机...");
        esp_bt_gap_start_discovery(ESP_BT_INQ_MODE_GENERAL_INQUIRY, 10, 0);
    }
}

/* ============ 歌单链接解析 ============ */
static bool pl_fetch_url(int i, char *out, size_t outsz)
{
    if (i < 0 || i >= s_pl_cnt) return false;
    char url[640];
    snprintf(url, sizeof(url), API_BASE "?types=url&source=%s&id=%s&br=128", s_pl[i].source, s_pl[i].id);
    int len = 0;
    char *body = http_get_alloc(url, &len);
    if (!body) return false;
    cJSON *r = cJSON_Parse(body);
    free(body);
    if (!r) return false;
    const char *u = cJSON_GetStringValue(cJSON_GetObjectItem(r, "url"));
    bool ok = u && u[0];
    if (ok) {
        strncpy(out, u, outsz - 1);
        out[outsz - 1] = 0;
    }
    cJSON_Delete(r);
    return ok;
}

static void pl_play_index(int i)
{
    char url[600];
    if (!pl_fetch_url(i, url, sizeof(url))) {
        ESP_LOGW(TAG, "歌单第%d首拿不到链接", i);
        return;
    }
    s_paused = false;
    start_playing(url, s_pl[i].name);
    s_cur_idx = i;
}

/* ============ player 任务 ============ */
static void player_task(void *arg)
{
    int64_t last_ctrl_ms = 0;

    while (1) {
        int64_t now = (int64_t)xTaskGetTickCount() * portTICK_PERIOD_MS;

        if (s_track_cmd != 0 && s_pl_cnt > 0) {
            int d = s_track_cmd;
            s_track_cmd = 0;
            int next;
            if (s_cur_idx < 0) next = (d > 0) ? 0 : s_pl_cnt - 1;
            else next = (s_cur_idx + d + s_pl_cnt) % s_pl_cnt;
            pl_play_index(next);
            last_ctrl_ms = 0;
        }
        if (s_stop_pipeline_req) {
            s_stop_pipeline_req = false;
            pipeline_stop();
        }
        if (!s_pipeline_running && s_bt_conn && s_wifi_ok && s_want_play && s_cur_url[0]) {
            s_start_pipeline_req = false;
            pipeline_start();
        }

        if (s_bt_conn && !s_audio_started) {
            if (s_check_ack_ok) {
                s_check_ack_ok = false;
                ESP_LOGI(TAG, "源端就绪，发送START");
                esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_START);
                last_ctrl_ms = now;
            } else if (now - last_ctrl_ms > 1000) {
                ESP_LOGI(TAG, "检查媒体通道...");
                esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_CHECK_SRC_RDY);
                last_ctrl_ms = now;
            }
        }

        if (s_connecting && !s_bt_conn) {
            if (now - (int64_t)s_connect_try_ts * portTICK_PERIOD_MS > 8000) {
                s_connecting = false;
                s_conn_fail_cnt++;
                if (s_conn_fail_cnt >= MAX_CONNECT_FAIL) {
                    s_conn_fail_cnt = 0;
                    s_peer_bda_valid = false;
                }
                xTimerStart(s_reconnect_timer, 0);
            }
        }

        if (s_pipeline_running && !s_bt_conn) {
            pipeline_stop();
        }

        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

/* ============ 蓝牙初始化 ============ */
static void bt_init(void)
{
    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_BLE));
    esp_bt_controller_config_t btcfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bt_controller_init(&btcfg));
#ifdef CONFIG_BTDM_CTRL_MODE_BTDM
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_BTDM));
#else
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT));
#endif
    esp_bluedroid_config_t bcfg = BT_BLUEDROID_INIT_CONFIG_DEFAULT();
    bcfg.ssp_en = true;
    ESP_ERROR_CHECK(esp_bluedroid_init_with_cfg(&bcfg));
    ESP_ERROR_CHECK(esp_bluedroid_enable());

    ESP_ERROR_CHECK(esp_bt_gap_register_callback(gap_cb));

    esp_bt_gap_set_device_name(LOCAL_BT_NAME);
    esp_bt_sp_param_t ptype = ESP_BT_SP_IOCAP_MODE;
    esp_bt_io_cap_t iocap = ESP_BT_IO_CAP_NONE;
    esp_bt_gap_set_security_param(ptype, &iocap, sizeof(uint8_t));
    esp_bt_pin_type_t pin_type = ESP_BT_PIN_TYPE_FIXED;
    esp_bt_pin_code_t pin_code = {'1', '2', '3', '4'};
    esp_bt_gap_set_pin(pin_type, 4, pin_code);

    esp_a2d_register_callback(&a2d_cb);
    ESP_ERROR_CHECK(esp_a2d_source_init());
    esp_a2d_source_register_data_callback(a2d_source_data_cb);

    /* AVRCP 目标角色：接耳机按键 */
    esp_avrc_psth_bit_mask_t allowed;
    if (esp_avrc_tg_get_psth_cmd_filter(ESP_AVRC_PSTH_FILTER_ALLOWED_CMD, &allowed) == ESP_OK) {
        esp_avrc_tg_set_psth_cmd_filter(ESP_AVRC_PSTH_FILTER_SUPPORTED_CMD, &allowed);
    }
    esp_avrc_tg_register_callback(avrc_tg_cb);
    esp_err_t ae = esp_avrc_tg_init();
    ESP_LOGI(TAG, "AVRCP TG init=%d", (int)ae);

    esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);

    char b[18];
    ESP_LOGI(TAG, "本机蓝牙 %s 名字=%s", bda2str(esp_bt_dev_get_address(), b, sizeof(b)), LOCAL_BT_NAME);
}

/* ================= 网页 API ================= */
static httpd_handle_t s_httpd;

static void resp_json(httpd_req_t *req, const char *json)
{
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_sendstr(req, json);
}

static int read_body(httpd_req_t *req, char *buf, int bufsz)
{
    int total = req->content_len;
    if (total <= 0 || total >= bufsz) return -1;
    int r = httpd_req_recv(req, buf, total);
    if (r < 0) return -1;
    buf[r] = 0;
    return r;
}

static cJSON *read_json_body(httpd_req_t *req)
{
    char buf[512];
    if (read_body(req, buf, sizeof(buf)) < 0) return NULL;
    return cJSON_Parse(buf);
}

/* ---- 首页 ---- */
static esp_err_t h_index(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

/* ---- 状态 ---- */
static esp_err_t h_status(httpd_req_t *req)
{
    cJSON *r = cJSON_CreateObject();
    cJSON_AddBoolToObject(r, "wifi_ok", s_wifi_ok);
    cJSON_AddStringToObject(r, "ip", s_wifi_ok ? s_ip : "");
    cJSON_AddStringToObject(r, "ssid", s_wifi_ssid);
    cJSON_AddBoolToObject(r, "bt_conn", s_bt_conn);
    cJSON_AddStringToObject(r, "bt_name", s_peer_name);
    cJSON_AddBoolToObject(r, "playing", s_pipeline_running);
    cJSON_AddStringToObject(r, "title", s_cur_title);
    cJSON_AddNumberToObject(r, "heap", esp_get_free_heap_size());
    char *s = cJSON_PrintUnformatted(r);
    cJSON_Delete(r);
    if (!s) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no mem");
    resp_json(req, s);
    cJSON_free(s);
    return ESP_OK;
}

/* ---- WiFi 配置 ---- */
static esp_err_t h_wifi(httpd_req_t *req)
{
    cJSON *j = read_json_body(req);
    if (!j) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad json");
    const char *ssid = cJSON_GetStringValue(cJSON_GetObjectItem(j, "ssid"));
    const char *pass = cJSON_GetStringValue(cJSON_GetObjectItem(j, "pass"));
    if (!ssid || !ssid[0]) { cJSON_Delete(j); return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"ssid空\"}"); }
    bool keep_old_pass = (!pass || !pass[0]) && s_wifi_pass[0] && strcmp(ssid, s_wifi_ssid) == 0;
    strncpy(s_wifi_ssid, ssid, sizeof(s_wifi_ssid) - 1);
    s_wifi_ssid[sizeof(s_wifi_ssid) - 1] = 0;
    if (!keep_old_pass) {
        strncpy(s_wifi_pass, pass ? pass : "", sizeof(s_wifi_pass) - 1);
        s_wifi_pass[sizeof(s_wifi_pass) - 1] = 0;
    }
    cJSON_Delete(j);
    nvs_save_wifi();
    wifi_apply_sta();
    resp_json(req, "{\"ok\":true}");
    return ESP_OK;
}

/* ---- WiFi 扫描 ---- */
static int cmp_rssi(const void *a, const void *b)
{
    const wifi_ap_record_t *x = a, *y = b;
    return (int)y->rssi - (int)x->rssi;
}

static esp_err_t h_wifi_scan(httpd_req_t *req)
{
    static wifi_ap_record_t recs[24];
    uint16_t num = 24;
    wifi_scan_config_t sc = {
        .ssid = NULL, .bssid = NULL, .channel = 0, .show_hidden = false,
        .scan_type = WIFI_SCAN_TYPE_ACTIVE,
        .scan_time = { .active = { .min = 120, .max = 120 } },
    };
    if (!s_wifi_ssid[0]) {
        /* 还没配网时 STA 没连，扫描要保证 STA 处于可扫状态 */
        esp_wifi_disconnect();
    }
    esp_err_t e = esp_wifi_scan_start(&sc, true);
    if (e != ESP_OK) {
        char m[96];
        snprintf(m, sizeof(m), "{\"error\":\"扫描失败 %d\"}", (int)e);
        return httpd_resp_sendstr(req, m);
    }
    esp_wifi_scan_get_ap_records(&num, recs);
    qsort(recs, num, sizeof(wifi_ap_record_t), cmp_rssi);

    cJSON *arr = cJSON_CreateArray();
    for (int i = 0; i < num; i++) {
        if (recs[i].ssid[0] == 0) continue;
        int dup = 0;
        for (int k = 0; k < i; k++) if (strcmp((char *)recs[k].ssid, (char *)recs[i].ssid) == 0) { dup = 1; break; }
        if (dup) continue;
        cJSON *o = cJSON_CreateObject();
        cJSON_AddStringToObject(o, "ssid", (char *)recs[i].ssid);
        cJSON_AddNumberToObject(o, "rssi", recs[i].rssi);
        cJSON_AddNumberToObject(o, "auth", recs[i].authmode == WIFI_AUTH_OPEN ? 0 : 1);
        cJSON_AddNumberToObject(o, "ch", recs[i].primary);
        cJSON_AddItemToArray(arr, o);
    }
    char *s = cJSON_PrintUnformatted(arr);
    cJSON_Delete(arr);
    resp_json(req, s ? s : "[]");
    if (s) cJSON_free(s);
    /* 扫描会打断 STA，恢复连接 */
    if (s_wifi_ssid[0] && !s_wifi_ok) esp_wifi_connect();
    return ESP_OK;
}

/* ---- 蓝牙列表 / 扫描 / 连接 / 忘记 ---- */
static esp_err_t h_bt_list(httpd_req_t *req)
{
    cJSON *arr = cJSON_CreateArray();
    for (int i = 0; i < s_scan_cnt; i++) {
        cJSON *o = cJSON_CreateObject();
        cJSON_AddNumberToObject(o, "i", i);
        cJSON_AddStringToObject(o, "bda", s_scan[i].bda);
        cJSON_AddStringToObject(o, "name", s_scan[i].name);
        cJSON_AddItemToArray(arr, o);
    }
    char *s = cJSON_PrintUnformatted(arr);
    cJSON_Delete(arr);
    resp_json(req, s ? s : "[]");
    if (s) cJSON_free(s);
    return ESP_OK;
}

static esp_err_t h_bt_scan(httpd_req_t *req)
{
    s_scan_cnt = 0;
    if (!s_discovering && !s_bt_conn) {
        s_discovering = true;
        esp_bt_gap_start_discovery(ESP_BT_INQ_MODE_GENERAL_INQUIRY, 10, 0);
    }
    resp_json(req, "{\"ok\":true}");
    return ESP_OK;
}

static esp_err_t h_bt_connect(httpd_req_t *req)
{
    cJSON *j = read_json_body(req);
    if (!j) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad json");
    int i = cJSON_GetNumberValue(cJSON_GetObjectItem(j, "i"));
    if (i < 0 || i >= s_scan_cnt) { cJSON_Delete(j); return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"序号无效\"}"); }
    esp_bd_addr_t bda;
    for (int k = 0; k < 6; k++) {
        char hex[3] = {s_scan[i].bda[k * 3], s_scan[i].bda[k * 3 + 1], 0};
        bda[k] = (uint8_t)strtol(hex, NULL, 16);
    }
    memcpy(s_peer_bda, bda, 6);
    strncpy(s_peer_name, s_scan[i].name, sizeof(s_peer_name) - 1);
    s_peer_name[sizeof(s_peer_name) - 1] = 0;
    cJSON_Delete(j);
    s_conn_fail_cnt = 0;
    s_peer_bda_valid = true;
    s_connecting = true;
    s_connect_try_ts = xTaskGetTickCount();
    nvs_save_peer(s_peer_bda, s_peer_name);
    if (s_discovering) { s_discovering = false; esp_bt_gap_cancel_discovery(); }
    if (s_bt_conn) esp_a2d_source_disconnect(s_peer_bda);
    esp_err_t e = esp_a2d_source_connect(s_peer_bda);
    if (e != ESP_OK) {
        char m[96];
        snprintf(m, sizeof(m), "{\"ok\":false,\"error\":\"连接发起失败 %d\"}", (int)e);
        resp_json(req, m);
    } else {
        resp_json(req, "{\"ok\":true}");
    }
    return ESP_OK;
}

static esp_err_t h_bt_forget(httpd_req_t *req)
{
    s_peer_bda_valid = false;
    s_peer_name[0] = 0;
    nvs_clear_peer();
    resp_json(req, "{\"ok\":true}");
    return ESP_OK;
}

/* ---- HTTP GET 工具 ---- */
static char *http_get_alloc(const char *url, int *out_len)
{
    esp_http_client_config_t cfg = {
        .url = url,
        .timeout_ms = 12000,
        .crt_bundle_attach = esp_crt_bundle_attach,
        .buffer_size = 512,
        .buffer_size_tx = 512,
    };
    esp_http_client_handle_t cl = esp_http_client_init(&cfg);
    if (!cl) return NULL;
    char *buf = NULL;
    *out_len = 0;
    esp_err_t e = esp_http_client_open(cl, 0);
    if (e != ESP_OK) {
        ESP_LOGE(TAG, "HTTP open 失败 %d(%s) heap=%u", (int)e, esp_err_to_name(e), (unsigned)esp_get_free_heap_size());
        esp_http_client_cleanup(cl);
        return NULL;
    }
    esp_http_client_fetch_headers(cl);
    int cap = 8192;
    buf = (char *)malloc(cap + 1);
    if (buf) {
        int n = 0;
        while (n < cap) {
            int r = esp_http_client_read_response(cl, buf + n, cap - n);
            if (r <= 0) break;
            n += r;
        }
        buf[n] = 0;
        *out_len = n;
        ESP_LOGI(TAG, "GET %d bytes heap=%u", n, (unsigned)esp_get_free_heap_size());
    }
    esp_http_client_close(cl);
    esp_http_client_cleanup(cl);
    return buf;
}

static void url_encode(const char *in, char *out, int outsz)
{
    static const char *hex = "0123456789ABCDEF";
    int p = 0;
    for (const unsigned char *s = (const unsigned char *)in; *s && p < outsz - 4; s++) {
        if ((*s >= 'a' && *s <= 'z') || (*s >= 'A' && *s <= 'Z') || (*s >= '0' && *s <= '9') ||
            *s == '-' || *s == '_' || *s == '.' || *s == '~') {
            out[p++] = (char)*s;
        } else {
            out[p++] = '%';
            out[p++] = hex[*s >> 4];
            out[p++] = hex[*s & 15];
        }
    }
    out[p] = 0;
}

/* ---- 搜索 ---- */
static esp_err_t h_search(httpd_req_t *req)
{
    char q[160] = {0};
    if (httpd_query_key_value(req->uri, "q", q, sizeof(q)) != ESP_OK) return httpd_resp_sendstr(req, "[]");
    char src[16] = {0};
    if (httpd_query_key_value(req->uri, "source", src, sizeof(src)) != ESP_OK) strcpy(src, "netease");
    for (char *p = src; *p; p++) if (*p >= 'A' && *p <= 'Z') *p += 32;
    /* music-api 现在只认这几个源，老地址/不支持的直接回退网易云 */
    if (strcmp(src, "netease") && strcmp(src, "bilibili") && strcmp(src, "joox")) strcpy(src, "netease");

    char enc[512];
    url_encode(q, enc, sizeof(enc));
    char url[768];
    snprintf(url, sizeof(url), API_BASE "?types=search&source=%s&name=%s&count=10&pages=1", src, enc);

    /* 上游偶发返回空数组或超时，重试最多 3 次 */
    cJSON *root = NULL;
    int last_len = 0;
    for (int attempt = 0; attempt < 3; attempt++) {
        int len = 0;
        char *body = http_get_alloc(url, &len);
        last_len = len;
        if (!body || len <= 0) {
            if (body) free(body);
            ESP_LOGW(TAG, "搜索第%d次失败 len=%d", attempt + 1, len);
            vTaskDelay(pdMS_TO_TICKS(400));
            continue;
        }
        cJSON *r = cJSON_Parse(body);
        free(body);
        if (!r) {
            ESP_LOGW(TAG, "搜索第%d次返回非JSON len=%d", attempt + 1, len);
            vTaskDelay(pdMS_TO_TICKS(400));
            continue;
        }
        if (cJSON_IsArray(r) && cJSON_GetArraySize(r) == 0) {
            cJSON_Delete(r);
            ESP_LOGW(TAG, "搜索第%d次空结果，重试", attempt + 1);
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }
        if (cJSON_IsObject(r)) {
            cJSON *er = cJSON_GetObjectItem(r, "error");
            if (er) {
                ESP_LOGW(TAG, "搜索第%d次上游报错: %s", attempt + 1, cJSON_IsString(er) ? er->valuestring : "?");
                cJSON_Delete(r);
                vTaskDelay(pdMS_TO_TICKS(400));
                continue;
            }
        }
        root = r;
        break;
    }
    if (!root) {
        char msg[96];
        snprintf(msg, sizeof(msg), "{\"error\":\"搜索失败，上游无响应(len=%d)\"}", last_len);
        return httpd_resp_sendstr(req, msg);
    }

    cJSON *out = cJSON_CreateArray();
    cJSON *it = NULL;
    if (cJSON_IsArray(root)) {
        cJSON_ArrayForEach(it, root) {
            cJSON *o = cJSON_CreateObject();
            cJSON_AddStringToObject(o, "id", cJSON_GetStringValue(cJSON_GetObjectItem(it, "id")) ? cJSON_GetStringValue(cJSON_GetObjectItem(it, "id")) : "");
            cJSON_AddStringToObject(o, "name", cJSON_GetStringValue(cJSON_GetObjectItem(it, "name")) ? cJSON_GetStringValue(cJSON_GetObjectItem(it, "name")) : "");
            cJSON *al = cJSON_GetObjectItem(it, "album");
            cJSON_AddStringToObject(o, "album", cJSON_IsString(al) ? al->valuestring : "");
            cJSON *ar = cJSON_GetObjectItem(it, "artist");
            cJSON *ai = cJSON_CreateArray();
            if (cJSON_IsArray(ar)) {
                cJSON *a2 = NULL;
                cJSON_ArrayForEach(a2, ar) if (cJSON_IsString(a2)) cJSON_AddItemToArray(ai, cJSON_CreateString(a2->valuestring));
            }
            cJSON_AddItemToObject(o, "artist", ai);
            cJSON_AddItemToArray(out, o);
        }
    }
    cJSON_Delete(root);
    char *s = cJSON_PrintUnformatted(out);
    cJSON_Delete(out);
    resp_json(req, s ? s : "[]");
    if (s) cJSON_free(s);
    return ESP_OK;
}

/* ---- 歌单 ---- */
static esp_err_t h_pl_get(httpd_req_t *req)
{
    cJSON *arr = cJSON_CreateArray();
    for (int i = 0; i < s_pl_cnt; i++) {
        cJSON *o = cJSON_CreateObject();
        cJSON_AddStringToObject(o, "source", s_pl[i].source);
        cJSON_AddStringToObject(o, "id", s_pl[i].id);
        cJSON_AddStringToObject(o, "name", s_pl[i].name);
        cJSON_AddStringToObject(o, "artist", s_pl[i].artist);
        cJSON_AddItemToArray(arr, o);
    }
    char *s = cJSON_PrintUnformatted(arr);
    cJSON_Delete(arr);
    resp_json(req, s ? s : "[]");
    if (s) cJSON_free(s);
    return ESP_OK;
}

static esp_err_t h_pl_add(httpd_req_t *req)
{
    cJSON *j = read_json_body(req);
    if (!j) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad json");
    if (s_pl_cnt >= MAX_PL) { cJSON_Delete(j); return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"歌单满了\"}"); }
    pl_item_t *p = &s_pl[s_pl_cnt];
    memset(p, 0, sizeof(*p));
    strncpy(p->source, cJSON_GetStringValue(cJSON_GetObjectItem(j, "source")) ? cJSON_GetStringValue(cJSON_GetObjectItem(j, "source")) : "", sizeof(p->source) - 1);
    strncpy(p->id, cJSON_GetStringValue(cJSON_GetObjectItem(j, "id")) ? cJSON_GetStringValue(cJSON_GetObjectItem(j, "id")) : "", sizeof(p->id) - 1);
    strncpy(p->name, cJSON_GetStringValue(cJSON_GetObjectItem(j, "name")) ? cJSON_GetStringValue(cJSON_GetObjectItem(j, "name")) : "", sizeof(p->name) - 1);
    strncpy(p->artist, cJSON_GetStringValue(cJSON_GetObjectItem(j, "artist")) ? cJSON_GetStringValue(cJSON_GetObjectItem(j, "artist")) : "", sizeof(p->artist) - 1);
    cJSON_Delete(j);
    if (!p->id[0]) return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"id空\"}");
    s_pl_cnt++;
    nvs_save_pl();
    resp_json(req, "{\"ok\":true}");
    return ESP_OK;
}

static esp_err_t h_pl_del(httpd_req_t *req)
{
    cJSON *j = read_json_body(req);
    if (!j) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad json");
    int i = (int)cJSON_GetNumberValue(cJSON_GetObjectItem(j, "i"));
    cJSON_Delete(j);
    if (i < 0 || i >= s_pl_cnt) return httpd_resp_sendstr(req, "{\"ok\":false}");
    for (int k = i; k < s_pl_cnt - 1; k++) s_pl[k] = s_pl[k + 1];
    s_pl_cnt--;
    nvs_save_pl();
    resp_json(req, "{\"ok\":true}");
    return ESP_OK;
}

/* ---- 播放 ---- */
static bool start_playing(const char *url, const char *title)
{
    if (!url || !url[0]) return false;
    if (s_pipeline_running) {
        s_stop_pipeline_req = true;
        s_want_play = false;
        for (int i = 0; i < 100 && s_pipeline_running; i++) vTaskDelay(pdMS_TO_TICKS(50));
    }
    strncpy(s_cur_url, url, sizeof(s_cur_url) - 1);
    s_cur_url[sizeof(s_cur_url) - 1] = 0;
    strncpy(s_cur_title, title ? title : "", sizeof(s_cur_title) - 1);
    s_cur_title[sizeof(s_cur_title) - 1] = 0;
    s_paused = false;
    s_want_play = true;
    pipeline_start();
    return true;
}

static esp_err_t h_play_i(httpd_req_t *req)
{
    cJSON *j = read_json_body(req);
    if (!j) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad json");
    int i = (int)cJSON_GetNumberValue(cJSON_GetObjectItem(j, "i"));
    cJSON_Delete(j);
    if (i < 0 || i >= s_pl_cnt) return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"序号无效\"}");
    pl_item_t *p = &s_pl[i];

    char url[640];
    snprintf(url, sizeof(url), API_BASE "?types=url&source=%s&id=%s&br=128", p->source, p->id);
    int len = 0;
    char *body = http_get_alloc(url, &len);
    if (!body || len <= 0) {
        if (body) free(body);
        return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"取链接失败\"}");
    }
    cJSON *r = cJSON_Parse(body);
    free(body);
    if (!r) return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"链接接口返回异常\"}");
    const char *music_url = cJSON_GetStringValue(cJSON_GetObjectItem(r, "url"));
    bool ok = music_url && music_url[0];
    if (ok) {
        s_cur_idx = i;
        start_playing(music_url, p->name);
    }
    cJSON_Delete(r);
    if (!ok) return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"无可用链接(版权/无音源)\"}");
    resp_json(req, "{\"ok\":true}");
    return ESP_OK;
}

static esp_err_t h_play_url(httpd_req_t *req)
{
    cJSON *j = read_json_body(req);
    if (!j) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad json");
    const char *u = cJSON_GetStringValue(cJSON_GetObjectItem(j, "url"));
    const char *t = cJSON_GetStringValue(cJSON_GetObjectItem(j, "title"));
    char url[600], title[96];
    if (!u || !u[0]) { cJSON_Delete(j); return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"链接空\"}"); }
    strncpy(url, u, sizeof(url) - 1); url[sizeof(url) - 1] = 0;
    strncpy(title, t ? t : "", sizeof(title) - 1); title[sizeof(title) - 1] = 0;
    cJSON_Delete(j);
    s_cur_idx = -1;
    start_playing(url, title);
    resp_json(req, "{\"ok\":true}");
    return ESP_OK;
}

static esp_err_t httpd_start_server(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.max_uri_handlers = 16;
    cfg.stack_size = 8192;
    cfg.lru_purge_enable = true;
    cfg.max_open_sockets = 4;
    cfg.server_port = 80;
    esp_err_t e = httpd_start(&s_httpd, &cfg);
    if (e != ESP_OK) { ESP_LOGE(TAG, "httpd 启动失败 %d", (int)e); return e; }
    httpd_uri_t u;
    u = (httpd_uri_t){ .uri = "/", .method = HTTP_GET, .handler = h_index };
    httpd_register_uri_handler(s_httpd, &u);
    u = (httpd_uri_t){ .uri = "/api/status", .method = HTTP_GET, .handler = h_status };
    httpd_register_uri_handler(s_httpd, &u);
    u = (httpd_uri_t){ .uri = "/api/wifi", .method = HTTP_POST, .handler = h_wifi };
    httpd_register_uri_handler(s_httpd, &u);
    u = (httpd_uri_t){ .uri = "/api/wifi/scan", .method = HTTP_GET, .handler = h_wifi_scan };
    httpd_register_uri_handler(s_httpd, &u);
    u = (httpd_uri_t){ .uri = "/api/bt/list", .method = HTTP_GET, .handler = h_bt_list };
    httpd_register_uri_handler(s_httpd, &u);
    u = (httpd_uri_t){ .uri = "/api/bt/scan", .method = HTTP_POST, .handler = h_bt_scan };
    httpd_register_uri_handler(s_httpd, &u);
    u = (httpd_uri_t){ .uri = "/api/bt/connect", .method = HTTP_POST, .handler = h_bt_connect };
    httpd_register_uri_handler(s_httpd, &u);
    u = (httpd_uri_t){ .uri = "/api/bt/forget", .method = HTTP_POST, .handler = h_bt_forget };
    httpd_register_uri_handler(s_httpd, &u);
    u = (httpd_uri_t){ .uri = "/api/search", .method = HTTP_GET, .handler = h_search };
    httpd_register_uri_handler(s_httpd, &u);
    u = (httpd_uri_t){ .uri = "/api/playlist", .method = HTTP_GET, .handler = h_pl_get };
    httpd_register_uri_handler(s_httpd, &u);
    u = (httpd_uri_t){ .uri = "/api/playlist", .method = HTTP_POST, .handler = h_pl_add };
    httpd_register_uri_handler(s_httpd, &u);
    u = (httpd_uri_t){ .uri = "/api/playlist/del", .method = HTTP_POST, .handler = h_pl_del };
    httpd_register_uri_handler(s_httpd, &u);
    u = (httpd_uri_t){ .uri = "/api/play", .method = HTTP_POST, .handler = h_play_i };
    httpd_register_uri_handler(s_httpd, &u);
    u = (httpd_uri_t){ .uri = "/api/playurl", .method = HTTP_POST, .handler = h_play_url };
    httpd_register_uri_handler(s_httpd, &u);
    ESP_LOGI(TAG, "网页服务已启动");
    return ESP_OK;
}

/* ============ 主入口 ============ */
void app_main(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    ESP_LOGI(TAG, "================ TWS PLAYER 启动 ================");

    s_reconnect_timer = xTimerCreate("reconn", pdMS_TO_TICKS(RECONNECT_DELAY_MS), pdFALSE, NULL, reconnect_cb);

    nvs_load_peer();
    nvs_load_wifi();
    nvs_load_pl();
    strncpy(s_cur_url, CONFIG_TWS_STREAM_URL, sizeof(s_cur_url) - 1);
    strncpy(s_cur_title, "默认测试曲", sizeof(s_cur_title) - 1);
    s_want_play = true;

    wifi_start();
    bt_init();
    httpd_start_server();

    if (s_peer_bda_valid) {
        char b[18];
        ESP_LOGI(TAG, "直接连上次耳机 %s", bda2str(s_peer_bda, b, sizeof(b)));
        s_connecting = true;
        s_connect_try_ts = xTaskGetTickCount();
        esp_a2d_source_connect(s_peer_bda);
    } else {
        xTimerStart(s_reconnect_timer, 0);
    }

    xTaskCreate(player_task, "player", 4096, NULL, 5, NULL);
}
