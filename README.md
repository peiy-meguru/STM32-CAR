# Trail · 差速循迹实验平台

把四路红外的读数交给控制器，每 10 ms 得到一对有符号的轮命令。相同的 C++17 代码既能在桌面上跑合成赛道，也能由 STM32F103ZE 固件调用。记录和分析工具用于回答三个问题：探头看到了什么、控制器要求什么、驱动端实际输出了什么。

[接口与状态机](docs/design.md) · [接线适配](docs/wiring.md) · [接线与验收](docs/hardware.md) · [日志与仿真](docs/lab.md) · [公开发布](docs/release.md) · [参与开发](CONTRIBUTING.md)

## 五分钟运行主机示例

需要 CMake 3.20+、Ninja 和 C++17 编译器。配置时若能找到 Python 3.11+，还会运行日志、工具和仿真测试。以下命令从仓库根目录执行，不需要接开发板或下载 HAL。

```sh
cmake -S . -B build/host -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build/host
ctest --test-dir build/host --output-on-failure
cmake --install build/host --prefix build/install
cmake -S examples -B build/example -G Ninja -DCMAKE_PREFIX_PATH="$PWD/build/install"
cmake --build build/example
ctest --test-dir build/example --output-on-failure -V
```

Windows PowerShell 可用 `./build.ps1 -HostTests`，Linux 或 macOS 可用 `./build.sh --host-tests` 代替前三行。[示例](examples/follow.cpp)模拟居中、偏左、按键停车。第 70 ms 左轮应慢于右轮，第 100 ms 进入制动，第 220 ms 两侧使能关闭。

## 在自己的项目中使用

对安装后的包调用 `find_package(Trail CONFIG REQUIRED)`。如果以源码依赖集成，改用 `add_subdirectory(path/to/trail)`。两种方式都只需 `target_link_libraries(my_app PRIVATE Trail::trail)`。库没有全局车体实例，也不要求 RTOS、堆分配或 HAL。

```cpp
#include <trail/navigation.hpp>

struct Robot {
    trail::Reflectance probes({{-1000, -245, 245, 1000}});
    trail::Mission mission{trail::Mode::Follow};

    trail::Motion update(uint8_t black_bits, bool read_ok, bool start_stop_edge) {
        trail::Input sample;
        sample.line = probes.sample(black_bits, read_ok);
        sample.pressed = start_stop_edge;  // 等探头预热后再请求启动
        return mission.tick(sample);
    }
};
```

控制库只输出有符号逻辑轮速与制动请求。下游应用在自己的适配层把请求映射为方向、极性和 PWM；本仓库的 F103 适配器还会应用物理左右轮校准曲线，并返回实际映射结果供日志诊断。每辆车保留一个 `Robot`。若使用自己的采样器，可直接构造 `trail::Line`。串口、调度器、日志与显示均在控制库之外。

## 选择固件

准备外部 SDK 后，Windows 运行 `./build.ps1 -Sdk <SDK目录> -Target display`，Linux 或 macOS 运行 `./build.sh --sdk <SDK目录> --target display`，省略目标参数构建全部镜像。首次运行先读[硬件说明](docs/hardware.md)。运动镜像用 PA0 启停，测距和红外在启动前需有有效值。

|目标|用途|
|---|---|
|`display`、`infrared`、`sonar`、`remote`|并口屏彩条、四探头、超声波与 NEC 遥控诊断|
|`ramp`、`ratio`|双轮从 15% 到 100% 循环扫描；左 50% 右 100% 限时 5 秒|
|`follow`、`record`|连续循迹；后者要求有可写的外部 Flash|
|`step`、`repeat`|单次短步并存档；连续短步，不依赖存储|
|`avoid`、`straight`|循迹绕障并重捕线；只用测距，累计直行 10 秒|
|`export`|通过调试器读取板载 SPI Flash 的日志区|
|`supervised`（可选）|SML 管理启停、循迹、绕障、完成和故障；启用方法见[扩展构建](docs/hardware.md#扩展构建)|
|`scheduled`（可选）|同一套 SML 任务在 FreeRTOS 上运行；[采集、控制、电机、显示分工](docs/design.md#任务调度)|

## 阅读顺序

- `core/include/trail/` 定义信号、导航和日志契约；`core/src/` 实现算法。
- `apps/` 按模式组合采样、执行、记录和界面。修改 [settings.hpp](apps/settings.hpp) 调整固件参数。
- `board/f103/` 包含 HAL 适配、外设、链接脚本和启动配置；`cmake/` 选择交叉工具链。
- `lab/trail_lab/` 是可独立安装的 Python 包，`tools/` 提供盘点和板上采集入口。
- `test/` 使用合成样本与模拟设备，`examples/` 独立验证安装后的库。

本版已通过主机测试和可选 SML/FreeRTOS 主机端测试；未执行 STM32F103 交叉构建，也未在实物上标定或验收。速度、绕障与圈时需以实测为准。代码按 [MIT](LICENSE) 授权，外部 SDK 与交叉工具链由使用者单独提供。
