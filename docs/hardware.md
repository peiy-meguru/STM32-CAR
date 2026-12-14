# F103ZE 适配与验收

## 构建

使用 CMake 3.20+、Ninja、GNU Arm Embedded（含 C++、nano 与 nosys）。Windows 使用 PowerShell，Linux 和 macOS 使用 Bash。外部 SDK 根目录可指向 STM32CubeF1 的 `Drivers` 上一级，或下列三个独立源码包的共同父目录。选择相互匹配的版本，保留厂商的授权文件。无需将 SDK 放入 Git。

```
cmsis_5/CMSIS/Core/Include/
cmsis-device-f1/{Include,Source/Templates/}
stm32f1xx-hal-driver/{Inc,Src}/
```

```powershell
# TRAIL_SDK、TRAIL_ARM_BIN 可用 -Sdk、-Toolchain 覆盖。工具在 PATH 时省略后者。
./build.ps1 -Target display
./build.ps1
```

```bash
# 环境变量 TRAIL_SDK、TRAIL_ARM_BIN 可用 --sdk、--toolchain 覆盖。
./build.sh --target display
./build.sh
```

ARM 与主机不要共用输出目录。默认固件在 `build/arm/board/f103`，含 ELF、BIN、HEX、MAP。链接器为栈预留至少 6 KiB。HSE 8 MHz 倍频至 72 MHz，失败时尝试 HSI 64 MHz。TIM5 计微秒，TIM2 每 50 µs 更新 100 级软件 PWM。主循环停止刷新超过 30 ms，定时器关闭使能。该措施依赖中断和 SysTick 正常运行。

## 扩展构建

默认只构建 13 个基础镜像。可选依赖放在独立目录，由调用者提供；构建不会联网，也不会把依赖头文件安装到 `Trail::trail`。以下命令使用环境变量保存依赖路径。

- `TRAIL_SML_INCLUDE` 指向 [boost-ext/sml](https://github.com/boost-ext/sml/tree/v1.1.13) 的 `include` 目录，含 `boost/sml.hpp`。已验证版本为 `v1.1.13`。
- `TRAIL_FREERTOS` 指向 [FreeRTOS-Kernel](https://github.com/FreeRTOS/FreeRTOS-Kernel/tree/V11.2.0) 的源码根目录，含 `tasks.c`、`include` 和 `portable`。已验证版本为 `V11.2.0`。启用它时也要提供 SML。

```powershell
./build.ps1 -HostTests -SmlInclude $env:TRAIL_SML_INCLUDE
./build.ps1 -Target supervised -SmlInclude $env:TRAIL_SML_INCLUDE

# 两项依赖都可用时：在主机运行真内核和模拟外设，在目标端链接 Cortex-M3 移植层。
./build.ps1 -HostTests -SmlInclude $env:TRAIL_SML_INCLUDE -Kernel $env:TRAIL_FREERTOS
./build.ps1 -Target scheduled -SmlInclude $env:TRAIL_SML_INCLUDE -Kernel $env:TRAIL_FREERTOS
```

Linux 和 macOS 将参数改为长选项：`./build.sh --host-tests --sml-include "$TRAIL_SML_INCLUDE"`、`./build.sh --target supervised --sml-include "$TRAIL_SML_INCLUDE"`。内核参数对应 `--kernel "$TRAIL_FREERTOS"`。两个脚本都会清空未提供的可选依赖缓存，并拒绝复用不匹配的 ARM 与主机输出目录。

直接使用 CMake 时对应 `-DTRAIL_SML_INCLUDE=...` 和 `-DTRAIL_FREERTOS=...`。在 Windows（多核、MinGW）或 Linux 上，`scheduled` 测试使用桌面内核移植层和合成外设，主动阻塞 40 ms 验证停车与恢复后的锁定。该测试不测量板上实时性。切换依赖时建议使用不同的 `-Out`，以免误用旧镜像。

`supervised`、`scheduled` 使用与 `avoid` 相同的接线。先架空车轮，在探头偏离中心、无回波或前方不足净空时分别按键，确认电机未启动；恢复有效输入后必须再次按键。通过 `diagnostics.supervisor` 观察[任务状态](design.md#任务状态)。

屏幕提示 `CENTER LINE` 时将中央探头移到黑线上，`NO ECHO` 时核对回波，`TOO CLOSE` 时确认前方净空，`LATE` 表示采样超期。`READY` 或 `FINISHED` 时可按键启动。

调度版上板后先保持架空，检查 `status=3`、空闲时 EN 全低、`heartbeat` 每秒约增加 100，刷新显示时不丢帧。调试器可观察 `diagnostics`：状态 4 表示命令链超时或断序，5 表示任务或调度器启动失败，6 表示内核断言，7 表示任务栈溢出。出现 4 至 7 时先排除原因，再复位。检查两个时钟方案下的周期、长时间运行的栈余量和中断延迟后再落地。

## 依据和接线

车辆、显示和存储器的物理引脚、极性、换算、时钟及设备几何集中在[板级适配配置](wiring.md)与 `board/f103/profile.h`、`settings.h`；应用层只接收逻辑线位、毫米、按键状态和左右轮千分比。

- 板级资料：STM32F103ZET6 精英版 V2，按原理图与引脚索引使用 FSMC Bank 1 NE4，16 位 Intel 8080 并口、240×320 RGB565。命令和数据分别在 `0x6C0007FE` 和 `0x6C000800`。PG12 片选、PG0 选数据、PD5 写、PD4 读、PB0 背光，板载复位。D0..3 为 PD14/15/0/1，D4..12 为 PE7..15，D13..15 为 PD8..10。
- 驱动探测：面板按控制器 ID 选择 ILI9341（`0x9341`）或 ST7789（`0x7789`、`0x8552`），未知型号不点亮。用 `diagnostics.flash_id` 检查存储器的 JEDEC ID。请在目标板上核对 `diagnostics.probe`、`detected_id`、`driver_id`、`heartbeat`、`clock_hz`、`status`。状态 1 表示时钟失败，2 表示面板失败，3 表示已进入运行阶段，结合心跳确认是否在持续执行。
- PA0 高有效，去抖 30 ms。上电时先稳定松开 30 ms，再按下才触发启动或清除确认。PE0/1/2/6 从车体左至右，高电平为黑。L298N 的右 EN1=PD12、IN1/2=PA5/6（前进 10），左 EN2=PD13、IN3/4=PA7/PD11（前进 01）。去掉使能跳帽，逻辑与电机电源共地。换向先关使能，制动时四个 IN 低且 EN 全开，停车后 EN 全关。
- 超声 PG9 发射，PG10 回波必须经适当分压或电平转换。遥控接收 PB9，空闲高。SPI2 模式 0，PB12 片选，PB13/14/15 接 SCK/MISO/MOSI，PG7 拉高取消另一设备片选。存储假设为兼容 25Q128 指令、容量字节 0x18 的芯片。
- 工程假设：方向、占空比、测距窗口、角速度、轮速比、面板初始化表与所有运动时长均待复测。调整 `apps/settings.hpp` 中逻辑行为的 `SETTINGS`、`COURSE`、`ROTATION`；调整实测接线、电平、左右轮 PWM 曲线、微秒换算与外设引脚时只改 `board/f103/wiring.h`、`profile.h`、`settings.h`，再重建。板型变化时核对地址、GPIO 复用和供电并记录测量结果。

## 台架次序

先断电布线，检查供电和共地，架空车轮，先测 ST-Link 参考电压约 3.3 V。PowerShell 使用 `./flash.ps1 -Image build/arm/board/f103/display.elf -MeasuredVolts $v -WheelsRaised`，Bash 使用 `./flash.sh --image build/arm/board/f103/display.elf --measured-volts "$v" --wheels-raised`。脚本只检查参数并调用 OpenOCD，不连接硬件测试。烧录后检查可见输出和心跳。黑屏时按供电、插槽和复位、MCU 心跳、ID 原始字、地址和线序、时序、初始化参数的顺序排查。

先看五色条及跳动方块，再以黑白卡检查红外方向、以已知距离平板检查超声，最后抬轮核对电机前进、制动和比例。断电后才更换跳线。记录电池电压、轮胎、赛道宽度、时间基准或外部计时方法及样本量。绕障先用可移走的软障碍低速试跑；无回波超过 300 ms 会停车，开阔场地应先验证测距覆盖。验收需保留每次的偏离、停机、完成时间与复位后数据，构建成功不能替代台架和赛道结果。
