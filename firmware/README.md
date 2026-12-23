# sync-one3 STM32 固件

面向 **sync-one3 v3.1** 音视频同步测试仪（`STM32F103C8T6 @ 72 MHz`）的嵌入式固件工程。

## 目录结构

```text
.
├── App/                    # 应用层业务代码（与 CubeMX 完全解耦，仅此目录使用 clang-format）
│   ├── app.h / app.c       # 微秒捕获引擎、PWM 门限、ADC 自动校准、按键状态机、UI 与串口协议
│   ├── oled_ssd1315.h/.c   # 0.96" I2C OLED (SSD1315/SSD1306) 驱动与 5×7 字库
│   └── .clang-format       # App/ 代码格式化规则
├── Core/                   # STM32CubeMX 生成的外设初始化与中断入口（仅 main.c 挂载 3 行）
├── Drivers/                # STM32F1xx HAL & CMSIS 驱动（精简拷贝）
├── cmake/                  # arm-none-eabi-gcc 工具链与 CubeMX CMake 配置
├── CMakeLists.txt          # 顶层构建脚本（自动输出 .elf / .hex / .bin）
├── CMakePresets.json       # Debug / Release 构建预设
└── firmware.ioc            # STM32CubeMX 工程配置
```

> **重新生成 CubeMX 代码**：打开 `firmware.ioc` 修改外设并点击 `Generate Code` 不会影响 `App/` 目录和 `CMakeLists.txt`；`Core/Src/main.c` 中的挂载代码位于 `USER CODE` 保护区，会自动保留。

---

## 环境依赖与编译

### 依赖工具
- `arm-none-eabi-gcc`（ARM GCC 交叉编译器）
- `cmake >= 3.22`
- `ninja`

### 编译命令

```bash
# Debug 版本（含调试符号 -O0 -g3）
cmake --preset Debug
cmake --build --preset Debug

# Release 版本（体积优化 -Os，推荐烧录使用，约 28 KB Flash / 3.7 KB RAM）
cmake --preset Release
cmake --build --preset Release
```

构建完成后会在 `build/Release/`（或 `build/Debug/`）生成：
- `sync-one3.elf`（供 GDB / OpenOCD / ST-Link 调试烧录）
- `sync-one3.hex`（供 FlyMcu / STM32CubeProgrammer 烧录）
- `sync-one3.bin`（供 `stm32flash` / `st-flash` 烧录）
- `compile_commands.json`（已默认开启 `CMAKE_EXPORT_COMPILE_COMMANDS=ON`，供 `clangd` 索引）

### 格式化应用层代码

```bash
clang-format -i App/*.c App/*.h
```

---

## 烧录方式

### 方式 1：SWD 接口（`J5`，推荐调试）
引脚顺序：`1: 3V3` / `2: SWDIO (PA13)` / `3: SWCLK (PA14)` / `4: GND`。

```bash
# 使用 st-flash
st-flash write build/Release/sync-one3.bin 0x08000000

# 或使用 OpenOCD (ST-Link)
openocd -f interface/stlink.cfg -f target/stm32f1x.cfg \
  -c "program build/Release/sync-one3.elf verify reset exit"
```

### 方式 2：USB Type-C 一键串口下载（板载 `CH340C` 自动 ISP）
硬件已集成标准 `DTR/RTS` 自动进入 Bootloader 电路（`SS8050` + `SS8550`），插上 Type-C 后可直接通过串口烧录：

```bash
# Linux 下使用 stm32flash（将 /dev/ttyUSB0 替换为实际串口）
stm32flash -w build/Release/sync-one3.hex -v -g 0x08000000 -i 'rts,-dtr,dtr:-rts' /dev/ttyUSB0
```
Windows 下可直接使用 **FlyMcu**（选择“DTR 低电平复位，RTS 高电平进 BootLoader”）或 **STM32CubeProgrammer**。

---

## 按键与界面操作（2×2 仪器阵列）

### 主测量模式（3 个视图循环）
- **视图 1**：超大字体实时 `Δt (ms)` + 折算帧数 + `A-LAG / A-LEAD / IN SYNC` + 平均值
- **视图 2**：统计详表（`LAST` / `AVG` / `MIN` / `MAX` / 抖动 `JIT` / 帧数）
- **视图 3**：光/声实时电平条（带门限刻度线）+ 电池电压与充电状态

| 按键 | 短按 | 长按（≥ 0.65 s） |
| --- | --- | --- |
| `UP/+` (`PB12`) | 切换帧率向上（`24→25→30→50→60`） | 同步提高光/声门限（`+50 mV`） |
| `DN/-` (`PB13`) | 切换帧率向下 | 同步降低光/声门限（`-50 mV`） |
| `OK/0` (`PB14`) | 清零统计数据 | 切换 `HOLD` 画面/统计冻结 |
| `MENU` (`PB15`) | 切换 3 个主视图 | 进入设置菜单 |

### 设置菜单
- 可调项：`FPS`、`Light TH`（光门限）、`Audio TH`（声门限）、`Auto Cal`（2 秒智能自动校准）、`Deadtime`（消抖死区 `150/250/400 ms`）、`UART Strm`（串口自动推送开关）、`Reset Stat`。
- `UP/DN` 移动或增减数值，`OK` 进入编辑/执行，`MENU` 返回。

### LED 指示（低电平点亮）
- **黄灯 (`PB0`)**：光信号触发瞬时脉冲（80 ms）
- **绿灯 (`PB1`)**：声信号触发瞬时脉冲（80 ms）
- **蓝灯 (`PC13`)**：正常 1 Hz 短闪心跳；`HOLD` 双闪；自动校准快闪

---

## 串口通信协议（USART1 `115200 8N1`）

> ⚠️ **上位机打开串口必须设置 `DTR=False, RTS=False`**，否则会触发板载 `CH340C` 一键下载电路导致单片机复位或卡在 Bootloader。

### 自动推送测量帧（JSON 行协议）
每次完成一次光/声配对（`Δt = t_audio - t_light`，正值=声滞后，负值=声超前）自动输出一行：

```json
{"dt_ms":18.42,"fps":24,"frames":0.44,"light_mv":2150,"audio_mv":1820,"vbat_mv":4080,"chg":0}
```
其中 `chg`：`0` = 电池供电/空闲，`1` = 充电中，`2` = 已充满。

### 上位机控制命令（`\n` 或 `\r\n` 结尾，不区分大小写）

| 命令 | 功能 |
| --- | --- |
| `GET_STATUS` | 查询完整运行状态、门限、统计与电量 JSON |
| `SET_FPS <24\|25\|30\|50\|60>` | 设置视频帧率 |
| `SET_TH_L <mv>` | 设置光比较器门限（`100 ~ 3200 mV`） |
| `SET_TH_A <mv>` | 设置声比较器门限（`1700 ~ 3200 mV`） |
| `AUTO_CAL` | 启动 2 秒智能自动校准（完成后推送 `cal_done` 事件） |
| `RESET_STATS` | 清零统计数据 |
| `STREAM <0\|1>` | 关闭/开启测量帧自动推送 |
| `HOLD <0\|1>` | 关闭/开启测量冻结 |
| `HELP` | 返回支持的命令列表 |

---

## 硬件引脚速查（冻结 v3.1）
完整硬件架构、BOM 与机械坐标见项目根目录 [AGENTS.md](../AGENTS.md)。

- `TIM1_CH1 (PA8)` / `TIM1_CH4 (PA11)`：光/声比较器上升沿 1 µs 同步捕获
- `TIM3_CH1 (PA6)` / `TIM3_CH2 (PA7)`：72 kHz PWM-DAC 动态门限
- `ADC1_IN0 (PA0)` / `IN1 (PA1)` / `IN3 (PA3)`：光/声模拟电平与 `VBAT/2` 电池采样（DMA 循环）
- `I2C1 (PB6/PB7)`：0.96" OLED（400 kHz，7-bit 地址 `0x3C`）
- `USART1 (PA9/PA10)`：`CH340C` USB 串口（`115200 8N1`）
