# 绕障仿真场景

`trail-lab obstacle` 驱动与固件相同的 10 ms `Mission`，外围用差速运动学模型产生循迹、超声回波和足迹净空。坐标为 +x 前进、+y 向右，单位是毫米；右绕为 `--side 1`，左绕为 `--side -1`。

```sh
PYTHONPATH=lab python -m trail_lab obstacle --scenario clear
PYTHONPATH=lab python -m trail_lab obstacle --scenario bypass --output bypass.csv
PYTHONPATH=lab python -m trail_lab obstacle --scenario blocked
PYTHONPATH=lab python -m trail_lab obstacle --scenario dropout
PYTHONPATH=lab python -m trail_lab obstacle --scenario lost
PYTHONPATH=lab python -m trail_lab obstacle --scenario collision
```

场景分别检查无障碍到达、避让并重新捕线、探路受阻、回波超时、绕行中丢线，以及起始足迹已与障碍重叠。`score` 要求障碍路线经过完整动作序列；最终 `success` 还要求无锁存故障、无车体碰撞、回到中央探头并抵达 1500 mm 终点。

场景基准采用 70 mm 半径圆障碍、130 mm 轴距、30 mm 车宽、标称 260 mm/s 轮速及 90 ms 一阶滞后。绕行例子将模拟横移持续时间设为 1520 ms；在这个估计模型中最小足迹净空约 20.7 mm。该量只用于回归比较，不是安全认证或实测间距。模型不包含轮胎打滑、地面附着、超声波波束宽度、回波多路径、车体真实外形或电池电压衰减。

因此模拟参数与 `Course::offset_ms` 的固件初值不同是有意保留的：仿真调参结果不能直接覆盖板上设置。实际净空、测距盲区、方向、恢复速度和默认绕行参数仍需在具备硬件和安全赛道时复验；本阶段不连接硬件。
