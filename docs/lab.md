# 从日志到一次可复现实验

在仓库根目录以 PowerShell 或 Bash 执行。Python 3.11+ 可直接运行，基础分析只依赖标准库。下面先用主机测试中的虚拟 Flash 生成样本。输出文件使用新路径，避免覆盖实验结果。

```powershell
./build.ps1 -HostTests
$env:PYTHONPATH = 'lab'
New-Item -ItemType Directory -Force data
./build/host/test/recording data/sample.bin
python -m trail_lab decode data/sample.bin data/history.csv
python -m trail_lab report data/history.csv --stride 10
python -m trail_lab filter data/history.csv data/usable.csv
python -m trail_lab turns data/history.csv data/left.csv --direction left --stride 10
```

Bash 对应的第一行是 `./build.sh --host-tests`，其余命令相同。

也可以 `python -m pip install .` 后使用 `trail-lab`。如果 Python 包已安装到别处，或 CMake 使用自定义目录，设置 `TRAIL_SIM_LIBRARY` 指向相同版本的 `trail_sim.dll`、`trail_sim.so` 或 `trail_sim.dylib`。只有从源码运行时才会自动查找本仓库 `build/host` 下的库。安装包运行仿真时需要显式指定库，分析日志则不需要。

## 日志生命周期

- `record` 和 `step` 均在 RAM 保存最近 512 个周期。环形区满后覆盖最早行。`record` 从起步帧开始每 10 帧落盘一次，并保留最终停车帧。`step` 正常步为 12 帧行驶、12 帧制动、1 帧停止；停稳后才批量写入。提前停车或掉电会导致步不完整。
- 16 MiB NOR 按 1 MiB 分区，从高地址寻找已有 ELOG v1 区；未找到时只有可写镜像会选择整区空白的位置初始化。区头占 256 B，余下 13104 个槽。载荷按页写入并回读，最后写完成标记。断电残槽占空间，下次从已使用末尾追加。完成标记不能检测任意数据损坏。
- `FLASH ERR` 表示介质不可用；`LOG FULL` 表示不足一次记录所需的 1 或 25 个槽。**先导出再回收**：空间不足且停车时，按下后 3 秒内松开再按，或持续按住 3 秒，将擦除当前日志区。需要重新按键才会启动。

|输入|选项|判据|
|---|---|---|
|调试器导出的帧区|`--source flash`（默认）|80 B 槽，末尾小端 `0xA55AA55A`，兼容旧式仅外层完成标记|
|含区头的完整日志分区|`--source region`|1 MiB，校验 ELOG v1 头后逐槽读|
|RAM 环形数组|`--source ram`|76 B 行，提交序号等于非零序号，按回绕顺序整理|
|带表头的 CSV|按扩展名处理|支持新表头以及历史 A4、A5 标签和布尔值|

记录按小端排列，字段顺序见 [codec.py](../lab/trail_lab/codec.py)。历史 A5/A4 分别表示运动和单步，驱动字段沿用旧的逻辑值推算语义。当前 A6/A7 分别表示运动和单步，`left_en_pwm`、`right_en_pwm` 与方向状态记录适配器应用接线、极性、左右轮曲线和通道交换后的结果；GPIO 电平仍是采样瞬间读数。A4/A5 继续可解码和分析。单步标签将周期、阶段和两个时长字段解释为步号、步阶段、步内毫秒和本次启动首序号。`flags` 从低至高为有效、制动、丢线、修正削顶、采样 I/O 成功、故障、保留、回波新鲜。`storage_latency_ms` 是此前一次写入延迟，最大 255；它不测量当前行本身。

## 从实物提取

先停车、架空车轮、测量参考电压，将实测伏数赋给 `$v`。使用与目标匹配的 ELF，确保 OpenOCD 和 `arm-none-eabi-nm` 在 PATH，或通过 `--openocd`、`--nm` 指定。以下为两种**独立**场景：

```powershell
$images = 'build/arm/board/f103'
# 当前运行 step，保留 RAM：短暂停核，读取后继续运行。
python tools/capture.py ram "$images/step.elf" captures/ram-01 --volts $v --wheels-raised
# 当前运行 record，读取外部 Flash：临时改写 MCU 程序，指定要恢复的原应用。
python tools/capture.py flash "$images/export.elf" captures/flash-01 --restore "$images/record.elf" --volts $v --wheels-raised
```

`export` 不需要屏幕。调试器读取 `trail_export` 邮箱的状态、总长度、请求号、完成号和块长度，按从 1 开始的块号提取最多 24000 B。传输失败也会尝试恢复；检查恢复后的心跳与状态。原始文件和 `history.csv` 保存在新目录，末行是 A4 时另存该次启动的 `latest-step.csv`。
## 数据是否足够调参

开头的合成示例产生 32 行，其中单步 25 行、连续运动 7 行，可用 17 行。`report` 应在两段中均显示 `sequence_gaps=0` 和 `irregular=0`。连续记录的 Flash 使用 `--stride 10`，RAM 用默认 1，单步始终按 1 检查。`--session N`、`--stage 0/1/2` 或 `--latest` 缩小范围，`--latest` 仅取最后一个连续分组。

- 先看 `invalid`、`stale`、`faults`、`incomplete_steps`，再看 `drive_mismatch` 与写入耗时。A6/A7 用已记录的适配器方向状态核对 GPIO 方向位并检查 PWM 范围；A4/A5 按旧的逻辑输出核对方向和占空比。使能脚瞬时电平取决于 PWM 相位。引脚一致仍不能证明轮胎实际转速。
- `excluded` 为每行记录首个排除原因。`filter` 剔除故障、停车、采样异常、驱动不一致、非行驶阶段、位置不可信、修正削顶和轮命令过低的行。用未过滤输入检查时序。`turns` 按物理探头位置判断左右，默认允许中间夹两帧中性读数，不跨缺帧或步号；输出中 `turn_id` 对应报告的窗口顺序。
- 在一次有足够变化的完整实验上运行 `python -m trail_lab fit data/experiment.csv --latest`。拟合目标为记录中的修正量，返回 Q10 的 P/I/D、常量偏差与残差均方根。至少需要 8 个可用样本且各信号独立变化。短示例不满足辨识条件；反演增益也不能给出车辆最优参数。
- 最近三段 A5 必须来自同档的三个不同会话，每段至少 100 行，至少半数可用，最后已停，时序、驱动、丢线和故障检查通过，最大写入耗时小于 10 ms，削顶率低于 20%，才提示 `ready_for_manual_review`。再人工复核赛道、偏差、姿态和停车距离，逐档将 `peak` 从 500 调到 750、1000。工具不会修改固件。

## 让同一控制器跑合成赛道

以下标定量用于演示。实际测量分别取直行距离与时间、对应千分比、定轮差转圈的车轴中点半径、左右命令、探头前伸距离及响应时间。估计假设速度线性、两轮满速相同且死区为零，可再用 `--set` 覆盖模型字段。

```powershell
python -m trail_lab params
python -m trail_lab check --random 25
python -m trail_lab calibrate --distance 1000 --seconds 2 --pwm 500 --radius 150 --left 600 --right 300 --lookahead 60 --lag 55 --output data/plant.json
python -m trail_lab sim --track mixed --plant data/plant.json --set width_mm=30 --set kp=600 --output data/run.csv --plot data/plot.svg
python -m trail_lab eval --plant data/plant.json --trials 2
python -m trail_lab sweep --field kp --from 200 --to 800 --step 100 --plant data/plant.json
python -m trail_lab suggest --top 3 --plant data/plant.json
```

`sim` 可选 `--mode follow/step/repeat`、`--ticks`、`--offset`（毫米）和 `--seed`。仿真 CSV 为轨迹数据，与原始硬件帧的列不同。`eval` 在 straight、entry_r400、left、mixed、s、random 上跑相同批次，试次交替从 ±8 mm 开始。`sweep` 与 `suggest` 用相同实验比较候选，每次只改一个参数。

分数越低越好：横向均方根毫米数 + 100 × 全白比例 + 0.01 × 平均绝对轮差 + 故障惩罚 1000 − 0.01 × 前进毫米数。演示标定的混合赛道可得到 `fault=0` 且 `blind=0.44`：默认允许全白时直行，所以无故障不等于始终看得见线。结合 SVG、有效位置与进度判断；打滑、反光、碰撞及绕障几何未在该模型中验证。

## 绕障场景

无需接硬件即可运行六个绕障和安全故障场景，示例与净空限制见[绕障仿真说明](obstacle.md)：

```powershell
python -m trail_lab obstacle --scenario bypass --output data/bypass.csv
python -m trail_lab obstacle --scenario blocked
python -m trail_lab obstacle --scenario lost
```

仿真使用估计运动参数；只有黑盒状态机是固件同源代码。输出不能替代实际测距和赛道验收。
## 外形和轨迹回放

```powershell
python -m trail_lab model data/car.obj --axle 130 --reach 60
python -m pip install '.[video]'
python -m trail_lab render --track s --camera overhead --output data/frames --frames 40
python -m trail_lab encode data/frames data/overhead.mp4 --fps 25
python -m trail_lab render --track mixed --camera chase --output data/demo.mp4
```

OBJ 使用参数生成几何体，不需要原始模型。输出 MP4 时会保留同名 `.frames` 目录便于检查。仿真和绘图使用毫米坐标，渲染用于观察轨迹，不能替代装配尺寸图。

## 实验文件清单与校验

从仓库根目录运行。假设待核对的实验文件位于 `data/samples/`，校验清单位于 `data/checks.txt`。

```sh
python tools/catalog.py list data/samples > data/inventory.jsonl
python tools/catalog.py verify data/samples data/checks.txt
```

`list` 逐行输出 JSON，记录相对路径、类型、文件大小和 SHA-256。输出文件应在扫描目录之外。可重复使用 `--exclude` 排除指定子目录。

`verify` 读取单独准备的 UTF-8 校验清单，每行依次为 SHA-256、两个空格和相对路径。空清单、重复条目、路径越界、文件缺失或散列不符都会使校验失败。两种清单均留在本地。
