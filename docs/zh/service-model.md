# 服务率模型

## 模型选择

| 压力方法 | `service_model='auto'` | 其他可选模型 |
|---|---|---|
| `q`（Q/WQ）、`q-halt` | `nominal` | `effective`、`head-adjusted` |
| `pw`、`cv-mp`（别名 `cv`） | `effective` | `nominal`、`head-adjusted` |

`nominal` 使用经过标定的物理相位服务率矩阵（包含静态车辆类别通行权限），不进行队首、放行反馈或接收空间修正。`head-adjusted` 仅修正队首影响。`effective` 综合队首、放行反馈和下游接收空间。`head_observation` 仅作用于队首修正。仅按转向提供的 `service_rates` 无法唯一分配至车道；此时 auto 模式告警并回退至 nominal，显式 effective 模式拒绝这类标定。有效服务率模型应采用车道标定。

```python
from sumo_mp import MPController
MPController('scenario.sumocfg', pressure='q')
MPController('scenario.sumocfg', pressure='q', service_model='effective')
MPController('scenario.sumocfg', pressure='pw')
MPController('scenario.sumocfg', pressure='cv-mp', discharge_feedback=False)
MPController('scenario.sumocfg', pressure='cv-mp', receiving_correction=False)
MPController('scenario.sumocfg', pressure='cv-mp', service_model='head-adjusted')
MPController('scenario.sumocfg', pressure='cv-mp', observation='subset',
             vehicle_types=['CV','CAV'], sample_penetration=0.3)
```

相关 CLI 参数：`--service-model {auto,nominal,head-adjusted,effective}`、`--no-discharge-feedback`、`--no-receiving-correction`、`--feedback-recovery-intervals 2`、`--feedback-min-green 3`、`--feedback-min-waiting-cv 2`。内部服务率单位为 veh/s，车道饱和流率标定输入为 veh/h。

### 1. 上游服务率与实际放行反馈

队首匹配依据车辆路径及车道通行权限。全量观测识别实际队首车辆；部分观测仅使用距停止线 `head_distance`（默认 3 m）以内可信的停车样本。未知队首时保留标定的名义分配比例。

通过受控车道连接及其内部连接车道识别唯一的停止线通过事件；明确的直接车道转换也计入。存在歧义的通过事件使反馈样本无效，而不是将放行量计为零。每次更新信号状态前累积各连接实际 G/g/s 通行时间，不计红灯及黄灯。纯红灯时段不产生零放行率观测。该反馈反映绿灯期间的实际通过率，不是对固有饱和流率的重新标定。

全量观测下，局部决策时段首尾均需至少一辆相关停车车辆，且实际绿灯时间至少 3 s，以避免将排队消散误判为服务受阻。反馈率为 `r=min(c,n/g)`，其中 c 为名义服务率、n 为通过车辆数、g 为绿灯时间。部分观测要求连续两个有效局部绿灯时段，且各时段首尾均至少有两个停车样本。已知代表性渗透率 p 时使用 `min(c,sum(n_cv)/(p*sum(g)))`；未知 p 时，仅连续两次零通过样本触发零反馈。这是一项启发式规则，不提供统计保证。

反馈即时生效，默认在下一次局部决策恢复一半、第二次局部决策完全恢复，除非获得新的有效反馈。恢复计数基于各路口的局部决策，而非全局仿真时间；适用于异步 VT 控制。黄灯通过不计入反馈。

### 2. 直接接收车道

接收车道指受控连接实际的 `toLane`，而非整条下游逻辑路段或车辆未来转向的目标车道。设目标车道长度为 L、最后一辆观测到的停车车辆前端位置为 x、阻塞密度 j（默认 0.15 veh/m）、可用空间系数 f（默认 0.9）：

```
tail = max(0, min(L,x)-1/j)
K = max(0, j*(f*L-(L-tail)))
```

无停车样本时取 tail=L；部分观测下这是乐观回退，并不意味着车道确实为空。队尾位置不按渗透率缩放。直接连接的 VT 储车约束使用同一估计式，均受 `storage_factor` 和 `jam_density` 影响。静态队列储车估计未考虑未来排队消散、行驶车辆及换道，因此可能高估或低估接收机会。共享接收空间只计一次。

若同一车道具有多个合法去向，通过 `getNextLinks()` 识别样本车辆的直接目标车道。无法区分时，相位评分在合法目标车道间分配一个车道预算（近似处理），VT 则保守检查每个可能目标。对于唯一车道连接，拓扑对应关系是确定的。

### 3. 相位评分与 VT

对每个候选相位，先以近期反馈限制队首兼容的服务率，再按有效绿灯内预计流入量检查各目标车道；若超过 K，则按比例缩放竞争流量。连接服务率汇总至逻辑转向。对受切换影响的转向，使用扣除选择损失后的有效绿灯时间；`select_phase` 仅应用一次切换折减。

仅在 effective 模式下，若所有候选相位评分为零，则优先选择具有正服务率的可行相位；若所有服务率估计也为零，则采用循环回退。修正作用于相位评分服务率，不改变压力定义、名义饱和流率标定、负荷线性规划、到达率估计或压力状态聚合。

有车道标定时，VT 的 `storage_mode='auto'` 选择 `connection`。`movement` 使用逻辑转向意图分配，`link` 使用汇总路段模型；仅有转向服务率矩阵或汇总覆盖值时，使用支持的汇总模式。连接储车约束使用名义服务率（全量观测下同时考虑现有车辆数量上限），而非已经受接收空间限制的评分服务率。同一物理接收车道共享一个预算；多个可能目标保守检查，部分观测不引入推断的车辆存量上限。清空、时间网格、最短间隔及可行相位约束同时适用。若无候选满足最短合法间隔，则采用循环回退，并在诊断中标记储车约束不可行。VT-PW/CV 评分使用计划间隔，后续 VT 筛选可能缩短间隔，不进行隐式不动点迭代优化。

参见[用户指南](README.md)、[英文说明](../en/service-model.md)和[验证报告](../../validation/README.md)。
