# sync-one3 3D 打印外壳（build123d 参数化模型）

面向 **sync-one3 v3.1** 冻结 PCB（`58.0 × 90.0 × 1.6 mm`）及 **方案 1（背面直焊 503040 锂电池）** 设计的参数化 3D 打印外壳，针对 **拓竹 Bambu Lab（0.4 mm 喷嘴）免支撑打印** 优化。

- **整机外形**：`63.2 × 95.2 × 18.4 mm`
- **总耗材体积**：约 `31.5 cm³`（PLA 约 `39 g`，拓竹标准速度约 `35~45 分钟` 一盘打完）
- **B-Rep 干涉校验**：11 项装配布尔交集检测全为 **`0.0000 mm³`**

---

## 目录与输出文件

```text
enclosure/
├── build_enclosure.py              # build123d 参数化建模 + 自动干涉检测 + 预览渲染脚本
├── output/
│   ├── sync-one3_all_plate.3mf     # ⭐ 三件套一盘排好版（139×127 mm，免支撑，直接用 Bambu Studio 切片）
│   ├── sync-one3_top_shell.{3mf,step,stl}     # 顶盖（已正面向下摆平 Z=0，免支撑）
│   ├── sync-one3_bottom_shell.{3mf,step,stl}  # 底壳（已背面向下摆平 Z=0，免支撑）
│   ├── sync-one3_keycaps.{3mf,step,stl}       # 2×2 掌机式一体键帽片（已裙边向下摆平 Z=0，免支撑）
│   └── sync-one3_assembly.step                # 完整装配体（PCB 原生坐标系，供 CAD 检查用）
└── preview/
    ├── enclosure_overview.png      # 3D 装配、内腔、打印摆放与爆炸图
    └── enclosure_sections.png      # X=29 / X=19 / Y=29 三向精确工程剖面图
```

---

## 拓竹 Bambu Studio / Bambuddy 切片与打印参数（推荐）

直接打开 **`output/sync-one3_all_plate.3mf`**（三件套已按免支撑姿态在 `Z = 0` 排好版，无需翻面摆盘；如需最高曲面精度或单独调色，也可拖入 3 个 `.step` 或单件 `.3mf`）：

> **使用 Bambuddy 注意**：CAD 导出的 `.3mf` 只含 3D 几何网格（不含 G-code），可用于 Bambuddy 项目归档或在 Bambu Studio 中一键打开；如需让 Bambuddy **直接下发给打印机打印**，请先用 **Bambu Studio / OrcaSlicer** 选定你的机型（P2S）和耗材点击 **切片（Slice）**，再导出 **`.gcode.3mf`** 上传到 Bambuddy。

| 项目 | 推荐设置 | 说明 |
| --- | --- | --- |
| **材料** | PLA / PLA+ / PETG | 顶盖与底壳推荐深灰/哑光黑；`keycaps` 可单独换红/橙/白撞色 |
| **喷嘴 / 层高** | `0.4 mm` / **`0.20 mm`**（键帽可用 `0.16 mm` 更顺滑） | 间隙已按 0.4 mm 喷嘴标定 |
| **墙数（Wall Loops）** | **`3` ~ `4` 层** | 保证 4 颗 M2.5 螺丝柱攻丝强度 |
| **填充（Infill）** | `15% ~ 20%`（Gyroid / 网格） | 轻便且刚性足 |
| **支撑（Support）** | **关闭（无需任何支撑）** | 顶盖 U 型缺口、底壳 45° 沉头过渡锥、键帽裙边均做了免支撑 DFM |
| **打印板** | 纹理 PEI 板 | 顶盖正面、底壳背面均朝下贴板，成品正反双面均匀磨砂质感 |

---

## 装配与五金件清单

- **螺丝**：4 颗 **`M2.5 × 12 mm`**（或 `M2.5 × 14 mm`）圆头/杯头内六角自攻或机牙螺丝（沉头孔 `Ø5.2 mm`，底壳通孔 `Ø2.8 mm`，顶盖预孔默认 `Ø2.2 mm` 塑料直接攻丝）。
  - *如果改用 M2.5 热熔铜螺母，只需在 `build_enclosure.py` 顶部将 `USE_HEATSET_INSERTS = True` 重新运行即可（预孔自动变为 `Ø3.5 mm`）。*
- **装配顺序（方案 1 电池 + 方案 A 正前方采集口）**：
  1. **焊接 `BPW34` 光电管**：将两根长引脚向前（`+Y` 方向）弯折 90°，使黑色感光面竖直朝向正前方（中心距板面约 `3.6 mm`），正好对准正前方带遮光檐的采光窗，可大幅减少室内顶灯干扰；**`MK1` 咪头保持平贴焊接不弯脚**，声波经正前方三槽格栅直接进入咪头；
  2. 先把 `FLY.503040.600` 电池用薄双面胶贴在 PCB 背面纯平区（`X=14..44, Y=9.5..49.5`），红黑裸线从背面穿过 `J3` 焊盘直焊固定（靠上侧近 `C2` = `VBAT+` 红线，靠下侧 = `GND-` 黑线）；
  3. 将 2×2 一体键帽片放入**顶盖**内侧（4 颗键帽自然穿过顶盖圆孔，0.8 mm 柔性连筋和防脱裙边留在内侧，按键顶面露出外壳 `1.35 mm`）；
  4. 将焊好电池的 PCB 放进**底壳**（电池落入底部限位筋内，电池线自然经右侧 10 mm 过线缺口通向 `J3`，PCB 四孔落在 4 根底壳螺柱上）；
  5. 合上**顶盖**（左侧与顶边止口自动对正防错位），从底壳背面拧入 4 颗 `M2.5 × 12 mm` 螺丝即完成！

---

## 修改参数与重新生成

所有尺寸和公差均集中在 [build_enclosure.py](build_enclosure.py) 顶部常量区（如 `USE_HEATSET_INSERTS`、`INCLUDE_RESET_PINHOLE`、`KEYCAP_STEM_D` 等），修改后运行：

```bash
# 如尚未创建虚拟环境：
uv venv --python 3.13 enclosure/.venv
uv pip install --python enclosure/.venv/bin/python build123d matplotlib numpy

# 重新生成 STEP/STL + 干涉检查 + 预览图：
enclosure/.venv/bin/python enclosure/build_enclosure.py
```
