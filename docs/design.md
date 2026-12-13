# 从探头到轮命令

一个 `Mission` 管一辆车。应用层负责时钟、输入采集和执行；控制器只对本周期输入和自身历史作决定。同一输入序列可在主机重放。阅读入口：[信号](../core/include/trail/signals.hpp)、[导航](../core/include/trail/navigation.hpp)、[记录](../core/include/trail/journal.hpp)。

```mermaid
flowchart LR
  pins[GPIO 与脉宽] --> filter[Reflectance / Echo / Button]
  filter --> input[Input]
  input --> mission[Mission.tick]
  mission -->|Run 且循迹| tracker[Tracker.steer]
  tracker --> motion[Motion]
  mission -->|其他阶段| motion
  motion -->|applied| bridge[encode 与 wheels]
  bridge -->|引脚回读| log[Recorder]
  motion --> log
  log --> lab[解码和分析]
```

## 周期契约

1. 每 10 ms 交付一帧。`pressed` 是消抖后的按下沿。`line.raw` 和 `black` 均为低四位，bit 0 在最左。启用三帧逐位多数表决时，前两帧无效，读失败后重新预热。先完成预热再启动。
2. 有效回波更新 `range.serial`。`nearest()` 取原始值与平滑值中的近者，避免中值滤波延迟近障响应。单个回波不能累计多次确认。超过 300 ms 未更新视为过期。
3. `tick` 返回接下来 10 ms 的输出。漏掉整帧时传 `on_time=false`，不补算多次。`request` 是策略请求，`applied` 包含限幅、通道校准与可选互换；正数向前，单位千分比。`brake` 区分主动制动和零使能滑行。板级程序只从一个入口写轮命令，随后取引脚快照。
4. 不在中断和主循环中并发调用同一对象。另接调度器时，由单一控制任务持有 `Mission`；采集任务传带时戳的完整快照。让显示与通信消费已完成的结果。

## 循迹策略

四探头位置按 −49、−12、12、49 mm 加权，最外侧归一为 ±1000。左侧黑线产生负修正，左轮变慢。`0x9` 和 `0xF` 的中心估计不可靠，前 40 ms 用最近六次方向投票，随后取零误差。全白默认给零位置，适合黑线落在两探头之间的情形。若全白意味着出界，启用 `search_white`，沿上次偏向搜索，500 ms 未找到则停车。

`Tracker` 的 P/I/D 系数为 Q10。误差按秒积分，积分限 ±2000，前次削顶时冻结，居中、丢失或不确定时衰减。微分每次保留 3/4 旧值。修正量是三项之和除以 1024，限制在 ±1000；遥测 `saturated` 仅表示修正被截断。车轮再按共同系数缩放，尽量保持轮速比。启动上限从 330 起，每帧增加 30，直至 `peak`。

`sharp` 改用分级降速并加强内轮转向，`adapt` 每 100 ms 在中心附近缓慢配平，`left_scale/right_scale` 可单独衰减通道。**`peak` 只约束循迹巡航**。绕行、台架和直行模式使用各自的轮命令，可超过该值。当前控制量为开环 PWM，没有编码器速度反馈。

## 任务状态

`apps/supervisor.hpp` 用 SML 管理单次任务的启动许可和结束原因。`Mission` 继续负责每个 10 ms 节拍的轮速、绕行动作和制动计时。两者各有一个调试字段：`diagnostics.supervisor` 表示任务状态，`diagnostics.phase` 表示具体动作。

|任务状态（数值）|触发条件|下一状态|
|---|---|---|
|Idle (0) 或 Finished (4)|新的启动按键、未请求结束、未超期、探头居中、有效距离至少 `clear_mm`（默认 280 mm）|Following (1)；配置非法直接 Fault (5)|
|Following (1)|下层进入 `Stop` 暂停避障|Avoiding (2)|
|Avoiding (2)|重新捕线并回正，恢复 `Run`|Following (1)|
|Following (1) 或 Avoiding (2)|按键结束、外部结束信号或运行故障|Braking (3)|
|Braking (3)|制动完成|正常 Finished (4)；故障 Fault (5)，复位后才能再启动|

启动条件不满足时丢弃按键。`Supervisor::tick(input, finish)` 的 `finish` 可接外部终点判定，持续为真会禁止再次启动。板上默认由操作员按键结束，未假定黑线特征能唯一标识终点。下表描述的是下层动作，基础镜像直接使用它们。

## 事件与迁移

下表时长和距离采用默认值。一次 `tick` 只使用一份传感器快照；返回 `Run` 时重新建立循迹历史，避免把绕行前的偏差引入微分。

|当前阶段|事件或守卫|结果|
|---|---|---|
|`Idle`|运动模式下按键，配置合法|进入 `Run` 并检查所需输入；诊断模式不启动车轮|
|`Run` 或绕行中|再次按键|取消重复，进入 `Brake`|
|`Run`|单步或重复达到 120 ms、比例实验达到 5 s、直行累计巡航达到 10 s|`Brake`；绕行不计入巡航时间|
|`Brake`|保持 120 ms|有故障进入 `Fault`，否则重复模式重新 `Run`，其余回 `Idle`；期间按键取消重复|
|`Run` 且测距|靠近时在 450 至 250 mm 间比例减速；近于或等于 250 mm 达到确认数|`Stop` 制动 150 ms。达到 280 mm 清除未完成的确认|
|`Stop`，循迹避障|固定侧转向 `Out`，至少 400 ms 且有新回波确认畅通|转入 `Offset`。再等 600 ms 仍不通则故障|
|`Stop`，直行避障|`Reverse` 250 ms，`Right` 最长 450 ms，必要时 `Left` 最长 900 ms|优先 350 mm 空间，退而取大于 200 mm 的较宽侧；均不通则故障|
|直行选侧|依据净空和障碍距离算转角，扣除探路已转角度|`Out` 补偿后进 `Offset`，补偿为零则直接进 `Offset`|
|`Offset`|循迹横移 750 ms；直行按障距加 150 mm 估时|`Parallel` 反转车头至平行，再 `Pass` 前进 600 ms|
|`Pass` 完成|直行模式在 `Verify` 停等新回波，最长 1500 ms；循迹模式直接返回|`In` 向线路转向再 `Seek`|
|`Seek`|循迹在 1800 ms 内看到 `0x2/0x4/0x6`；直行走 120 ms|`Align` 回正后 `Run`，循迹超时故障|
|`Offset`、`Pass`、`Seek`|新回波不超过 80 mm|制动并锁存阻塞故障|

`Fault` 关闭使能，排除原因后复位或重建对象。非法配置在启动前直接拒绝，其余运动故障先制动。故障码：`0x2001` 配置，`0x2002` 错过周期，`0x2003` 红外无效，`0x2004` 丢线，`0x2005` 测距失效，`0x2006` 通路阻塞，`0x2007` 记录介质不可用。记录启动前的空间不足由应用拦截，见[日志生命周期](lab.md)。
