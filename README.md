# ESP32 TWS 蓝牙耳机播放器

ESP32-WROOM-32E（经典 ESP32，无 PSRAM）固件：自动扫描并连接经典蓝牙 A2DP 耳机，拉取 HTTP MP3 流解码播放，自带配网/歌单网页控制面板。

## 环境要求

- ESP-IDF 5.5.3
- ESP-ADF release/v2.x（提供 `esp-adf-libs`、`audio_sal`、`audio_hal`、`audio_pipeline`、`audio_stream`、`esp_peripherals`）

```bash
git clone -b release/v2.x --recursive https://github.com/espressif/esp-adf.git
cd esp-adf && git submodule update --init --recursive
export ADF_PATH=$PWD
git clone -b v5.5.3 --recursive https://github.com/espressif/esp-idf.git
cd esp-idf && ./install.sh esp32
. ./export.sh
```

## 编译

```bash
cd tws-player
idf.py set-target esp32
idf.py build
```

`dependencies.lock` 已固定组件版本，构建时会自动从 components.espressif.com 拉取。

## 配置（烧录前改）

改 `sdkconfig.defaults` 或 `idf.py menuconfig` → TWS Player 配置：

```
CONFIG_TWS_WIFI_SSID="你的2.4G名称"
CONFIG_TWS_WIFI_PASS="密码"
CONFIG_TWS_STREAM_URL="https://.../xxx.mp3"
CONFIG_TWS_TARGET_NAME="耳机名关键字，留空=第一个音频设备"
```

## 烧录

```
bootloader.bin      -> 0x1000
partition-table.bin -> 0x8000
tws_player.bin      -> 0x10000
```

## 上电行为

1. 初始化 NVS / Wi-Fi（APSTA：既有配网热点 `ESP-TWS-Setup`，也连路由器）/ 经典蓝牙（本机名 `ESP-TWS-PLAYER`）
2. NVS 有上次配对耳机则直接连，失败或没记录则扫描音频设备
3. 连上后 CHECK_SRC_RDY → START → 拉 HTTP MP3 流 → 解码 → 喂 A2DP
4. 断开 3 秒后自动重连；Wi-Fi 断开自动重连
5. 连上路由器后可通过 `http://<设备IP>/` 网页配网、扫耳机、搜歌加歌单

## 本次修改

- `wifi_start()` 里 `esp_wifi_set_config(WIFI_IF_STA, ...)` 和 `esp_wifi_connect()` 原先在 `esp_wifi_start()` 之前调用，导致 STA 配置无效、无法连接路由器热点；已改为先 `esp_wifi_start()` 再 `wifi_apply_sta()`。
- AP 信道由固定 `1` 改为 `0`（让 IDF 自动选信；STA 连上后顺便迁到 STA 信道，避开热点与路由器同信道冲突）。
