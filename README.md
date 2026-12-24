# sync-one3 — 音视频同步测试仪（STM32F103C8T6 + USB 串口 + 中上位 OLED + 2×2 仪器按键）

基于 **STM32F103C8T6** 打造的便携式音视频同步（Lip-Sync / AV Sync）测试仪 **`sync-one3` (v3.1)**，对标专业仪器 Sync-One2 的手持前向检测体验，并针对**手持黄金比例、软件友好的 2×2 仪器按键、外壳一体化装配、个人轻松手工焊接、USB 串口一键烧录与上位机通信、嘉立创 4 层免费打样券**做了全面优化：

- **黄金比例中上位 OLED 屏（`HS96L03W2C03` / `C5248080`）**：将 0.96 寸白光 I2C OLED 模块（SSD1315 兼容 SSD1306，27.8 × 27.2 mm，自带 4 颗 M2 安装孔）布置在 `58 × 90 mm` 机身**中上黄金视区**（屏中心 `Y = 63.4 mm`，占板长 `70.4%`），上方紧贴前向光电管与麦克风，下方留足单手握持与拇指操作空间。
- **2×2 专业仪器按键阵列（与 OLED 软件菜单一一对应）**：摒弃容易误解为四向方向键的十字布局，改用 `6×6×6 mm` 贴片轻触开关（`TS666TP 160gf` / `C5369149`，配合 3D 打印 2×2 掌机式一体键帽片与外壳顶面齐平微凸），按**左列调节（`UP/+`、`DN/-`）+ 右列功能（`OK/0`、`MENU`）**对称排布（20 mm 宽横距 × 12.5 mm 纵距，防误触）。
- **100% 纯平背面锂电池仓（方案 1 裸线直焊）**：Bottom 背面 **0 贴片器件**；随着 OLED 上移，OLED 下侧 2 颗 M2 安装孔同步上移至 `Y = 52.5 mm`，使背面 **`32 mm × 41 mm` 锂电池仓（`X=13..45 mm, Y=9..50 mm`）实现 0 插件焊脚 + 0 安装孔 100% 纯平**，直接双面胶贴装 3.7 V 600 mAh **`FLY.503040.600`**（`C5154894`）带保护板软包锂电池，裸线从背面直焊入右下 `J3` 焊盘（不焊塑壳以保持整机极薄）。
- **正前方采集 + 精简环境声学前端（方案 A）**：移除 3.5 mm 音频座与模拟开关，`U3`（`RS8552XK` 双运放）专职承担**两级驻极体麦克风前放 + 主动带通滤波**；`D1` (`BPW34`) 长引脚向前弯折 90° 对准外壳**正前方遮光采光窗**（有效隔离室内顶灯干扰），`MK1` (`GMI6027P-2C36DB-RF75` / `C529950`) 平贴焊接配合**正前方三槽拾音格栅**，手持平视 OLED 即可直指电视测量。
- **`CH340C` USB 串口 + 一键自动 ISP 下载 + 上位机通信**：Type-C 经 `USBLC6-2SC6` 接入免晶振 **`CH340C`**（`C84681`，3.3 V 供电且 `V3` 短接 `3V3`），搭配 `SS8050`/`SS8550` 一键下载电路，一根 Type-C 线完成充电 + 免跳线一键烧录 + PC 上位机实时通信；左侧保留 `J5` 4P SWD 接口支持 ST-Link 硬件调试。
- **清晰实线模块化原理图（A1 图框）**：6 大带框模块 + 大号加粗红色中文功能标题，模块内全部采用**连续绿色实线导线 + 自动节点圆点**连接，跨模块信号统一使用外向**网络端口（Net Port）+ 标准电源/地符号**，在嘉立创 EDA 中打开即清晰可读。

---

## 0. 仓库结构与当前进度

| 目录 | 内容 | 当前状态 | 详细文档 |
| --- | --- | --- | --- |
| `manufacturing/` | 4 层 PCB Gerber、BOM、SMT 坐标、原理图、网表 | ✅ 已下单打样/采购（v3.1 冻结） | — |
| `firmware/` | STM32F103C8T6 嵌入式固件（CubeMX + CMake + `App/`） | ✅ 已完成（0 警告编译 `.elf/.hex/.bin`） | [firmware/README.md](firmware/README.md) |
| `enclosure/` | `build123d` 参数化 3D 外壳（拓竹免支撑 `.3mf/.step/.stl`） | ✅ 已完成（方案 A 正前方采集口，0 干涉） | [enclosure/README.md](enclosure/README.md) |
| `software/` | PC 上位机软件（实时延迟曲线、统计与门限控制） | ⏳ 待硬件初步测试后开发 | — |

---

## 1. 2×2 仪器按键布局与 OLED 软件菜单搭配方案

按键采用**左列调参、右列功能**的 2×2 仪器按键阵列（全部低电平有效，STM32 内部上拉），配合 128×64 OLED 软件状态机如下：

```text
          ┌───────────────────────────────┐
          │   [D1 光电]  (●)  [MK1 麦克]   │  ← 顶端前向传感器
          │  ┌─────────────────────────┐  │
          │  │   HS96L03W2C03  0.96"   │  │  ← 中上位 OLED 黄金视区
          │  │    +18.4 ms   24fps     │  │     (屏中心 Y = 63.4mm)
          │  └─────────────────────────┘  │
          │                               │
          │     [ UP/+ ]      [ OK/0 ]    │  ← 上排：SW2 / SW4
          │                               │
          │     [ DN/- ]      [ MENU ]    │  ← 下排：SW3 / SW5
          │                               │
          │  [CH340C]  [USB-C]  [TP4056]  │  ← 底部接口与充电区
          └───────────────────────────────┘
```

| 物理位置 | 位号 / 丝印 | STM32 引脚 / 网络 | 主测量界面（实时测 Δt） | 菜单 / 设置界面 |
| --- | --- | --- | --- | --- |
| **左上** | `SW2` (`UP/+`) | `PB12` / `KEY_UP` | 短按：切换下一帧率（24→25→30→50→60 fps）<br>长按：手动提高光/声触发门限 | 短按：光标上移 / 数值 `+` |
| **左下** | `SW3` (`DN/-`) | `PB13` / `KEY_DOWN` | 短按：切换上一帧率<br>长按：手动降低触发门限 | 短按：光标下移 / 数值 `-` |
| **右上** | `SW4` (`OK/0`) | `PB14` / `KEY_OK` | 短按：**清零统计（Reset Avg/Min/Max）**<br>长按：**保持/恢复读数（Hold）** | 短按：**确认选中 / 进入子项** |
| **右下** | `SW5` (`MENU`) | `PB15` / `KEY_MENU` | 短按：**切换视图**（大字 Δt ↔ 统计表 ↔ 实时光/声电平条）<br>长按：**进入系统设置菜单**（帧率 / 门限 / 串口流 / 零点校准） | 短按：**返回上一级 / 退出菜单** |

---

## 2. STM32F103C8T6 引脚分配表（固件与上位机开发参考）

| 引脚 | 网络名 | 复用功能 / 用途 | 备注 |
| --- | --- | --- | --- |
| `PA0` (Pin 10) | `LIGHT_ANA` | `ADC1_IN0` | 光电二极管 TIA 模拟输出（0.15 V ~ 3.3 V，光越强电压越高） |
| `PA1` (Pin 11) | `MIC_ANA` | `ADC1_IN1` | 两级麦克风带通前放模拟输出（1.65 V 中点） |
| `PA3` (Pin 13) | `VBAT_ADC` | `ADC1_IN3` | 锂电池电压 1/2 分压采样（100 kΩ / 100 kΩ + 100 nF） |
| `PA6` (Pin 16) | `PWM_LIGHT_TH` | `TIM3_CH1` | PWM-DAC（10 kΩ + 100 nF）设定光触发比较器动态门限 |
| `PA7` (Pin 17) | `PWM_AUDIO_TH` | `TIM3_CH2` | PWM-DAC（10 kΩ + 100 nF）设定声触发比较器动态门限 |
| `PA8` (Pin 29) | `LIGHT_TRIG` | `TIM1_CH1` | 光脉冲高速比较器输出（`TIM1` 硬件微秒级上升沿捕获） |
| `PA11` (Pin 32) | `AUDIO_TRIG` | `TIM1_CH4` | 音频脉冲高速比较器输出（与 `PA8` 共享 `TIM1` 时基，零时钟偏移测 Δt） |
| `PA9` / `PA10` | `UART1_TX` / `UART1_RX` | `USART1` | 经 1 kΩ 保护电阻接 `CH340C`（一键 ISP 烧录 + PC 上位机串口通信） |
| `PA13` / `PA14` | `SWDIO` / `SWCLK` | SWD 调试口 | 引出至左侧 `J5` 4P 排针（1: 3V3, 2: SWDIO, 3: SWCLK, 4: GND） |
| `PB0` / `PB1` | `LED_LIGHT` / `LED_AUDIO` | GPIO Output | 低电平点亮：黄灯（光触发）/ 绿灯（声触发） |
| `PC13` (Pin 2) | `LED_STATUS` | GPIO Output | 低电平点亮：蓝灯（系统运行状态） |
| `PB6` / `PB7` | `OLED_SCL` / `OLED_SDA` | `I2C1` | 接中上位 `DISP1` (`HS96L03W2C03`：1=GND, 2=VCC, 3=SCL, 4=SDA)，含 4.7 kΩ 上拉 |
| `PB8` / `PB9` | `CHG_STAT` / `STDBY_STAT` | GPIO Input (5V FT) | 监测 TP4056 充电 / 充满状态（低电平有效，5 V 耐压引脚） |
| `PB12` ~ `PB15` | `KEY_UP` / `KEY_DOWN` / `KEY_OK` / `KEY_MENU` | GPIO Input Pull-Up | 2×2 阵列 `6×6×6 mm` 轻触按键（`SW2`~`SW5`），按下接地 |
| `NRST` / `BOOT0` | `NRST` / `BOOT0_PD` | 复位与启动模式 | 接入 `CH340C` `DTR`/`RTS` 自动 ISP 电路（正常运行时 `BOOT0` 由 10 kΩ 下拉） |
| `PD0` / `PD1` | `OSC_IN` / `OSC_OUT` | HSE 8 MHz | `X32258MSB4SI`（8 MHz ±10 ppm）+ 2× 20 pF 负载电容 |

---

## 3. STM32 固件编译、烧写与上位机串口通信指南

完整固件编译与操作手册见 [firmware/README.md](firmware/README.md)。

1. **固件编译（`arm-none-eabi-gcc` + `cmake` + `ninja`）**
   ```bash
   cd firmware
   cmake --preset Release && cmake --build --preset Release
   # 产物：firmware/build/Release/sync-one3.{elf,hex,bin} 及 compile_commands.json
   ```
2. **方式 A：Type-C 一键串口 ISP 烧录（免下载器，推荐日常更新）**
   - 插上 USB Type-C 线连接电脑（Windows 安装 WCH `CH340` 驱动，macOS/Linux 免驱），拨动右侧电源开关 `SW1` 上电。
   - 打开 **FlyMCU**、**STM32CubeProgrammer (UART 模式)** 或 Linux `stm32flash`，勾选 **DTR 低电平复位、RTS 高电平进 BootLoader**，一键烧写 `sync-one3.hex` 并自动复位运行。
3. **方式 B：SWD 在线仿真调试**
   - 使用 **ST-Link V2** / **DAP-Link** 连接左侧 `J5`，用 `st-flash` / OpenOCD 直接下载和单步调试。
4. **PC 上位机串口通信协议（`115200 8N1`）**
   - ⚠️ 上位机打开串口时**必须设置 `DTR=False, RTS=False`**，防止触发板载 `CH340C` 一键下载电路导致 MCU 复位或卡在 Bootloader。
   - 实时测量帧推送（JSON 行协议）：
     `{"dt_ms":18.42,"fps":24,"frames":0.44,"light_mv":2150,"audio_mv":1820,"vbat_mv":4080,"chg":0}\n`
   - 支持控制命令：`GET_STATUS` / `SET_FPS <24|25|30|50|60>` / `SET_TH_L <mv>` / `SET_TH_A <mv>` / `AUTO_CAL` / `RESET_STATS` / `STREAM <0|1>` / `HOLD <0|1>` / `HELP`。

---

## 4. 立创商城（LCSC）手焊友好型核心 BOM 清单

完整 **43 种 / 101 颗** 元器件清单见 [sync-one3_BOM.xlsx](file:///work/gitlab.xiaomi/v-songyoufa/lceda/sync-one3/manufacturing/sync-one3_BOM.xlsx) 与 [sync-one3_BOM.csv](file:///work/gitlab.xiaomi/v-songyoufa/lceda/sync-one3/manufacturing/sync-one3_BOM.csv)：

| 位号 | 型号 | 封装 | 立创编号 | 数量 | 作用与焊接说明 |
| --- | --- | --- | --- | --- | --- |
| `U1` | `STM32F103C8T6` | LQFP-48 | `C8734` | 1 | 主控 MCU（0.5 mm 脚距，刀头烙铁+助焊剂拖焊） |
| `Y1` | `X32258MSB4SI` | SMD-3225 | `C2682774` | 1 | 8 MHz ±10 ppm 晶振 |
| `DISP1` | **`HS96L03W2C03`** | OLED 4P TH | **`C5248080`** | 1 | 0.96" 白光 I2C OLED（SSD1315，27.8×27.2 mm，中上位布置） |
| `D1` | `BPW34` | 插件 TH | `C85128` | 1 | Vishay 高速宽光谱 PIN 光电二极管（**折弯 90° 朝前焊**） |
| `MK1` | **`GMI6027P-2C36DB-RF75`** | 插件 Ø6×2.7 mm (P1.9) | **`C529950`** | 1 | 赢海全向驻极体麦克风（-36 dB / 75 dB 高信噪比 / 2.2 kΩ，兼容原 6022 焊盘） |
| `U2`, `U3` | `RS8552XK` | SOIC-8 | **`C236999`** | 2 | 润石双路零漂移轨到轨运放（`U2` 光电 TIA，`U3` 两级麦放带通） |
| `U4` | **`COS3202SR`** | SOP-8 (兼容 SOIC-8) | **`C49304671`** | 1 | 思科微双路 40 ns 轨到轨推挽高速比较器（光/声硬件触发） |
| `U5` | **`CH340C`** | SOP-16 | **`C84681`** | 1 | 沁恒 USB 转串口芯片（内置晶振，3.3 V 供电，1.27 mm 脚距易手焊） |
| `Q2`, `Q3` | `SS8050` / `SS8550` | SOT-23-3 | `C2150` / `C8542` | 2 | 一键串口 ISP 自动下载开关管（控制 `NRST` / `BOOT0`） |
| `U6` | `TP4056-42-ESOP8` | ESOP-8 | `C16581` | 1 | 500 mA 锂电充电 IC（底部开 **Ø1.2 mm 背面补锡孔**） |
| `U7` | `ME6211C33M5G-N` | SOT-23-5 | `C82942` | 1 | 3.3 V 500 mA 低压差 LDO |
| `Q1`, `D2` | `AO3401A` / `B5819W SL` | SOT-23 / SOD-123 | `C5122001` / `C8598` | 2 | USB/锂电自动负载共享电源路径管理 |
| `J2`, `U8` | `TYPE-C-31-M-12` / `USBLC6-2SC6` | SMD 16P / SOT-23-6 | `C165948` / `C2687116` | 2 | USB Type-C 接口及 ESD 防护 |
| `J3`, `J5` | `B2B-PH-K-S(LF)(SN)` / `PZ254V-11-04P` | TH 2.0/2.54 mm | **`C131337`** / `C2691448` | 2 | 锂电焊盘（方案 1 裸线直焊，不焊 `J3` 塑壳）与左侧 SWD 4P 调试口 |
| 锂电池 | **`FLY.503040.600`**（远阳） | `5.0×30×40 mm` | **`C5154894`** | 1 | 3.7 V 600 mAh 带保护板软包锂电，贴于 PCB 背面纯平仓并裸线直焊 `J3` |
| `SW1` | `SK-12D07VG3` | TH 卧式 3P | `C49284736` | 1 | 右侧电源拨动开关 |
| `SW2`~`SW5` | **`TS666TP 160gf`** (`6×6×6 mm`) | SMD 6×6×6 | **`C5369149`** | 4 | 2×2 仪器按键阵列（首韩 6×6×6 mm 贴片轻触开关） |
| `SW6` | `TS-1187A-B-A-B` | SMD 5.1×5.1×1.5 | `C318884` | 1 | 右侧矮脚硬件复位键（防误触） |
| `FB1` | `GZ2012D601TF` | **0805** | `C1017` | 1 | 600 Ω @ 100 MHz 铁氧体磁珠（数字/模拟电源隔离） |
| `LED1`~`LED5` | `KT-0805R/G/B/Y` | **0805** | `C2295`/`C2297`/`C2293`/`C2296` | 5 | 充电红/充满绿/系统蓝/光触发黄/声触发绿 |
| 阻容器件 | 厚声 / 三星 / 基美 **0805** | **0805** | 见完整 BOM（含 `C17414`/`C599826`/`C599924`） | 70 | 全部采用 **0805** 常用现货（37 颗电阻 + 33 颗电容），手焊轻松 |

---

## 5. 嘉立创 4 层板免费打样下单参数
- **外形尺寸**：`58.0 mm × 90.0 mm`（远小于 `100 mm × 100 mm` 免费券上限）
- **层数与板厚**：4 层 FR-4，`1.6 mm`（Top / Inner1 GND / Inner2 3V3 / Bottom）
- **过孔与线宽**：信号 8 mil、电源 12 mil、机械过孔 0.3/0.6 mm（无盲埋孔/微孔）
- **表面处理**：免费券默认 **OSP**（或符合条件时选沉金 ENIG），单片出货 5 片

---

## 6. 工程与交付文件清单

### 硬件生产文件（`manufacturing/`）
- 嘉立创 EDA 专业版完整工程包：[sync-one3.epro2](sync-one3.epro2)
- 4 层 Gerber 制版压缩包：[manufacturing/sync-one3_Gerber.zip](manufacturing/sync-one3_Gerber.zip)
- 完整采购 BOM（含立创 C 编号）：[manufacturing/sync-one3_BOM.xlsx](manufacturing/sync-one3_BOM.xlsx)、[manufacturing/sync-one3_BOM.csv](manufacturing/sync-one3_BOM.csv)
- SMT 坐标文件（mm）：[manufacturing/sync-one3_PickAndPlace.xlsx](manufacturing/sync-one3_PickAndPlace.xlsx)、[manufacturing/sync-one3_PickAndPlace.csv](manufacturing/sync-one3_PickAndPlace.csv)
- PCB 多层图纸、BOM 与钻孔 PDF：[manufacturing/sync-one3_PCB.pdf](manufacturing/sync-one3_PCB.pdf)
- 实线模块化原理图与网表：[manufacturing/sync-one3_Schematic.png](manufacturing/sync-one3_Schematic.png)、[manufacturing/sync-one3_Schematic.svg](manufacturing/sync-one3_Schematic.svg)、[manufacturing/sync-one3_Netlist.enet](manufacturing/sync-one3_Netlist.enet)

### STM32 嵌入式固件（`firmware/`）
- 编译、烧录与协议手册：[firmware/README.md](firmware/README.md)
- 应用层核心代码（与 CubeMX 解耦）：[firmware/App/app.h](firmware/App/app.h)、[firmware/App/app.c](firmware/App/app.c)、[firmware/App/oled_ssd1315.h](firmware/App/oled_ssd1315.h)、[firmware/App/oled_ssd1315.c](firmware/App/oled_ssd1315.c)
- CubeMX 工程与 CMake 构建：[firmware/firmware.ioc](firmware/firmware.ioc)、[firmware/CMakeLists.txt](firmware/CMakeLists.txt)、[firmware/CMakePresets.json](firmware/CMakePresets.json)

### 3D 打印外壳（`enclosure/`，整机 `63.2 × 95.2 × 18.4 mm`，全免支撑）
- 切片与装配指南：[enclosure/README.md](enclosure/README.md)
- `build123d` 参数化建模脚本：[enclosure/build_enclosure.py](enclosure/build_enclosure.py)
- 拓竹一键排盘 `.3mf`（三件套免支撑排好版，用 Bambu Studio 切片导出 `.gcode.3mf` 即可）：[enclosure/output/sync-one3_all_plate.3mf](enclosure/output/sync-one3_all_plate.3mf)
- 单件 `.3mf` / `.step` / `.stl` 与完整装配体：[enclosure/output/](enclosure/output/)
- 3D 装配与三向工程剖面预览：[enclosure/preview/enclosure_overview.png](enclosure/preview/enclosure_overview.png)、[enclosure/preview/enclosure_sections.png](enclosure/preview/enclosure_sections.png)
