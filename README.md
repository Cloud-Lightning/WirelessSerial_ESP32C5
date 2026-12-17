# Rotor-C5 · ESP32-C5 无线串口与 CAN-FD 调试桥 (`v1.0.0`)

<p align="left">
  <img src="https://img.shields.io/badge/Version-v1.0.0-2563eb?style=flat-square" alt="Version">
  <img src="https://img.shields.io/badge/MCU-ESP32--C5-0ea5e9?style=flat-square&logo=espressif" alt="ESP32-C5">
  <img src="https://img.shields.io/badge/ESP--IDF-v5.5-059669?style=flat-square" alt="ESP-IDF">
  <img src="https://img.shields.io/badge/Submodule-Clight-7c3aed?style=flat-square" alt="Clight">
  <img src="https://img.shields.io/badge/CAN--FD-64B_%2B_BRS-ea580c?style=flat-square" alt="CAN-FD">
  <img src="https://img.shields.io/badge/Wi--Fi_6-2.4G_%2F_5G-0284c7?style=flat-square" alt="Wi-Fi 6">
  <img src="https://img.shields.io/badge/License-GPL--3.0-2563eb?style=flat-square" alt="GPL-3.0 License">
</p>

**Rotor-C5** 是面向机器人与汽车总线调试的 ESP32-C5 双频无线调试器固件，支持 **2.4G / 5G Wi-Fi 6 UDP 透传**、**64 字节 CAN-FD + BRS（1M / 5M）**、**外设硬件级 CAN ID 范围滤波**、**UART 自动成帧（`AUTO` / `A55A` / `RAW` / `BIN_A55A`）**、**ST7735 128×128 彩屏交互**，以及 **免装软件网页端调参 / 无线 OTA / 图片与 GIF 自动转码**。

- **配套上位机仓库**：[Rotor (Rust + GPUI 调试工作台)](https://github.com/Cloud-Lightning/Rotor)
- **底层驱动框架**：[Clight (Git Submodule)](https://github.com/Cloud-Lightning/Clight)
- **项目展示与直链下载页**：[Rotor-Web](https://cloud-lightning.github.io/Rotor-Web/)

---

## 核心特性与实测指标

- **双频高吞吐**：5G 频段实测 **32 ID × 64B CAN-FD + BRS 780.8 fps** 稳态零丢包。
- **CAN 硬件 ID 范围滤波**：默认全收；接入高负载汽车总线时，可在上位机、网页或小屏旋钮一键切换 11-bit / 29-bit 硬件范围滤波，无关报文在外设硬件层直接丢弃。
- **网页端配置 & 图片/GIF 转码**：默认热点 `Rotor-C5-2.4G`（密码 `12345678`，后台 `http://192.168.4.1/`），支持浏览器选图 / GIF 自动居中裁剪缩放为 `128×128` 并上传播放。

---

## Release 二进制说明与烧录（为什么有两个 `.bin`？）

在 [Releases v1.0.0](https://github.com/Cloud-Lightning/WirelessSerial_ESP32C5/releases/tag/v1.0.0) 中提供两个固件文件，用途完全不同：

| 文件名 | 大小 | 用途与包含内容 | 适用场景 |
| :--- | :--- | :--- | :--- |
| **`Rotor-C5-v1.0.0-factory.bin`** | ~10 MB | **整片出厂合并固件**（含 `bootloader` `0x2000` + `partition_table` `0x8000` + `ota_data` `0xf000` + App `0x20000` + `SPIFFS` `0x820000`） | **全新空板首次 USB 线刷**，一条命令从 `0x0` 写入全部内容 |
| **`Rotor-C5-v1.0.0-ota.bin`** | ~1.6 MB | **纯应用层 OTA 升级包**（仅含 App 分区代码，不含分区表与存储区） | **已刷过固件的设备**，通过网页 `192.168.4.1` 或 Rotor 上位机无线升级 |

### 一键线刷命令（全新空板推荐）
```bash
# Windows 批处理（将 COM17 替换为你的实际串口号）
flash_factory.bat COM17

# 或跨平台直接调用 esptool
python -m esptool --chip esp32c5 -p COM17 -b 460800 --before default-reset --after hard-reset write-flash 0x0 Rotor-C5-v1.0.0-factory.bin
```

---

<a id="clight-guide"></a>
## 从 GitHub 拉取与接入 Clight 框架（源码编译指南）

本工程通过 **Git Submodule** 方式直接引入 [`Cloud-Lightning/Clight`](https://github.com/Cloud-Lightning/Clight) 作为底层外设驱动框架（封装了 `bsp_can_esp32` TWAI-FD 与硬件范围滤波、`bsp_uart`、`bsp_spi` 等），无需手动复制框架文件。

### 1. 拉取完整源码（含 Clight 子模块）
```bash
git clone --recursive https://github.com/Cloud-Lightning/WirelessSerial_ESP32C5.git
cd WirelessSerial_ESP32C5
```

> **如果此前忘记加 `--recursive` 直接 `git clone` 了，发现 `Clight/` 目录是空的**：执行下面这条命令即可一键补齐子模块：
> ```bash
> git submodule update --init --recursive
> ```

### 2. 项目如何接入 Clight 与 LVGL
工程根目录 `CMakeLists.txt` 已自动完成依赖挂载：
- `Clight` 子模块位于仓库根目录 `Clight/`，由 `EXTRA_COMPONENT_DIRS` 自动接入 ESP-IDF 构建系统；
- `lvgl` 界面库通过 `main/idf_component.yml` 在首次编译时自动拉取到 `managed_components/lvgl__lvgl`；
- 如需同步 `Clight` 框架上游最新提交，可在项目根目录执行：
  ```bash
  git submodule update --remote Clight
  ```

### 3. 使用 ESP-IDF 编译与烧录
环境要求：**ESP-IDF v5.5+**（已配置好 `idf.py` 环境）。

```bash
idf.py set-target esp32c5
idf.py build
idf.py -p COM17 flash monitor
```
*(Linux / macOS 将 `COM17` 替换为 `/dev/ttyACM0` 或 `/dev/cu.usbmodem*`)*

---

## 硬件开源文件（Altium Designer）

本仓库 `hardware/` 目录已完整开源 ESP32-C5 无线调试器的原理图、PCB、封装库与 3D 结构模型，全部采用相对路径组织，下载后用 Altium Designer 直接打开即可正常关联库文件：

- **`hardware/ad_prj/Wireless_Serial_Esp32c5/Wireless_Serial_Esp32c5.PrjPcb`**：Altium Designer 完整工程（含原理图 `Sheet1.SchDoc`、PCB `PCB1.PcbDoc`、BOM 表与 OutJob 输出配置）
- **`hardware/ad_lib/`**：配套原理图库 `myad_lib.SchLib` 与 PCB 封装库 `myad_lib.PcbLib`（工程内已通过 `..\..\ad_lib\` 相对路径直接引用）
- **`hardware/PCB1.step`**：整板 3D STEP 模型
- **`hardware/LCD.png`**：1.44 寸彩屏参考图

### 外壳 3D 模型与 3D 打印装配说明

- **整体外壳与按键 3D 模型**：[`hardware/3d-model/Rotor-C5-3D-Model.zip`](hardware/3d-model/Rotor-C5-3D-Model.zip)

3D 打印受材料收缩与打印公差影响，组装前请注意以下 3 处修整与填充：

1. **屏幕修改处**：因 3D 打印公差可能导致屏幕无法直接装入，需要用手工刀适当修整屏幕边缘对应的 3D 打印壳体位置。
2. **按键修改处**：需要用手工刀修整图中标注的 **1** 和 **2** 两处位置，避免因 3D 打印误差导致按键塞不进去，或导致整块 PCB 无法顺利装入外壳。
3. **屏幕背面支撑**：屏幕背面与后背 PCB 板之间的空隙，尽量使用**单面泡沫胶**填充，以保证屏幕稳固、不会向内塌陷。

| 屏幕边缘修整位置 | 按键 1 / 2 号位置修整参考 |
| :---: | :---: |
| ![屏幕3D模型修改处](hardware/3d-model/screen_trim_note.png) | ![按键3D模型修改处](hardware/3d-model/button_trim_note.png) |
