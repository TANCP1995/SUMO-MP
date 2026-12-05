# SUMO-MP 使用说明

## 概述

SUMO-MP 是面向 SUMO 微观仿真的 Max-Pressure 信号控制 Python 软件包。
它读取现有 SUMO 路网与车辆观测数据，自动构建逻辑路段（Logical Link）和转向关系，
通过 TraCI 或 libsumo 控制指定信号灯。不修改原始路网、需求、车辆路径或车辆动力学模型。

## 安装

需要 Python 3.10 或更高版本、单独安装的 SUMO，以及匹配的 TraCI 或 libsumo 接口。
VT-MP 使用 SciPy 的线性规划求解器。安装提供的 Wheel：

```sh
python -m pip install "sumo_mp-1.0.2-py3-none-any.whl[traci,vt]"
python -m sumo_mp --version
```

若现有环境已具备依赖，可添加 `--no-deps`。闭环验证环境为 SUMO/TraCI 1.26.0、
Python 3.12.7。测试范围见[验证报告](../../validation/README.md)。Wheel 不包含 SUMO 可执行文件。

## 使用方法

直接传入现有 `.sumocfg` 文件。通常无需额外预处理。路网应具有有效的信号方案和候选绿灯相位。
如果初始灯态不是可接管的绿灯，使用软接管时段；`--initial-phase first-green` 仅用于零时刻空路网启动。

```sh
sumo-mp scenario.sumocfg
sumo-mp scenario.sumocfg --pressure q --length-weighted --interval 15
sumo-mp scenario.sumocfg --pressure pw --timescale variable
sumo-mp scenario.sumocfg --pressure cv-mp --gui
```

若 SUMO 不在 PATH 中，通过 `--binary <FILE>` 指定位置。例如 Windows：

```powershell
sumo-mp scenario.sumocfg --binary "C:\Program Files (x86)\Eclipse\Sumo\bin\sumo.exe"
```

### 压力计算方法

| `--pressure` 取值 | 说明 |
|---|---|
| `q` | 车辆数（Q-MP）；添加 `--length-weighted` 后按逻辑路段长度归一化。 |
| `q-halt` | 停车车辆数；速度阈值由 `--stop-speed` 指定（m/s）。 |
| `pw` | 基于车辆在逻辑路段上位置的加权压力（PW-MP）。 |
| `cv-mp` | 基于车辆已在路段停留的时间与自由流旅行时间之比（CV-MP）。默认方法。 |

压力方法与固定/可变决策间隔独立选择。每次决策不一定切换相位；`--interval` 不是信号周期长度。

### 仿真与决策时间选项

| 选项 | 说明 | 默认值 |
|---|---|---|
| `--backend <TYPE>` | `traci` 或 `libsumo` | `traci` |
| `--binary <FILE>` | SUMO 可执行文件 | `sumo` |
| `--seed <INT>` | 仿真随机种子 | 0 |
| `--gui` | 启用 SUMO-GUI（仅 TraCI） | 关闭 |
| `--tls <ID>` | 指定信号灯 ID，可重复 | 全部 |
| `--end-time <TIME>` | 仿真绝对结束时间上限（s） | 未设置 |
| `--control-start <TIME>` | 相对于初始化时刻的 MP 开始请求（s） | 0 |
| `--control-end <TIME>` | 相对于初始化时刻的 MP 结束请求（s） | 未设置 |
| `--timescale <TYPE>` | `fixed` 固定或 `variable` 可变（VT-MP） | `fixed` |
| `--interval <FLOAT>` | 固定决策间隔（s） | 15 |
| `--min-interval <FLOAT>` | VT 最小计划间隔（s） | 5 |
| `--max-interval <FLOAT>` | VT 最大计划间隔（s） | 60 |
| `--interval-grid <FLOAT>` | VT 间隔精度（s），须与仿真步长对齐 | 1 |
| `--kappa <FLOAT>` | VT 缩放系数，(1, 2] | 1.6 |
| `--rho-max <FLOAT>` | 用于 VT 计算的负荷上限 | 0.9 |
| `--yellow <FLOAT>` | 黄灯时间（s） | 3 |
| `--all-red <FLOAT>` | 全红时间（s） | 1 |
| `--switching-loss <FLOAT>` | 等效服务损失时间（s），非物理清空时间 | max(0, 黄灯+全红−0.5) |
| `--min-green-time <FLOAT>` | 最小连续绿灯时间（s） | 1 |
| `--max-green-time <FLOAT>` | 最大连续绿灯时间（s） | 未设置 |

默认最大绿灯约束在常规决策时检查；`--constraint-policy strict-green` 可在最大绿灯截止时触发决策。
默认黄灯和全红时间是仿真参数，不代表真实路口安全认证。

### 指定控制时段

```sh
sumo-mp scenario.sumocfg --control-start 900 --control-end 4500
```

未设置控制时段参数时，MP 控制覆盖整个仿真时段。指定时段后，预热阶段仍由原方案控制，
同时持续积累车辆观测信息。每个信号灯在合法绿灯时软接管，保留其计划剩余绿灯，之后首次决策。
到达结束请求时刻后不再启动新 MP 决策，完成当前决策周期后在相同绿灯状态下交还原始程序。
实际接管和退出时刻因信号灯而异，应预留退出所需仿真时间。恢复原程序不等于恢复原绝对协调相位差。

### 观测数据与车辆权重

| 选项 | 说明 | 默认值 |
|---|---|---|
| `--observation <TYPE>` | `all` 全部车辆或 `subset` 样本车辆 | 根据车辆类型自动选择 |
| `--vehicle-type <ID>` | 观测的车辆类型 ID，可重复 | 未设置 |
| `--vehicle-class <CLASS>` | 建模车辆类别，可重复 | 全部车辆类别 |
| `--flow-window <TIME>` | 到达流率统计窗口（s） | 300 |
| `--turning-window <TIME>` | 转向比例统计窗口（s） | 300 |
| `--sample-penetration <FLOAT>` | 已知且具有代表性的样本比例 (0, 1] | 未设置 |
| `--vehicle-weighting <TYPE>` | `none` 不加权或 `passengers` 人数加权 | `none` |
| `--vehicle-weight-scope <TYPE>` | `both` 上下游或 `upstream` 仅上游 | `both` |

```sh
sumo-mp scenario.sumocfg --pressure cv-mp --observation subset --vehicle-type CV
sumo-mp scenario.sumocfg --vehicle-weighting passengers --vehicle-weight-scope upstream
```

车辆类型 ID 由 SUMO 需求文件定义。部分观测的 VT-MP 默认只能使用样本到达流率；
如已知代表性渗透率，或提供自定义到达估计器，则可估计全体到达流率。
人数权重优先使用正的车载人数，否则使用车辆类型/类别的备用权重（默认小汽车 1、公交 15、有轨电车 30）。
权重作用于压力，不改变物理服务率及储车空间。默认考虑公交计划停站。

### 有效压力观测长度

默认使用原有完整逻辑路段。可通过以下选项限制压力计算的观测距离（米）：

| 选项 | 说明 | 默认值 |
|---|---|---|
| `--observation-length <FLOAT>` | 上下游统一最大观测长度 | 未设置（完整路段） |
| `--upstream-observation-length <FLOAT>` | 从逻辑路段末端向上游截取，优先于统一设置 | 未设置 |
| `--downstream-observation-length <FLOAT>` | 从逻辑路段起点向下游截取，优先于统一设置 | 未设置 |

```sh
sumo-mp scenario.sumocfg --pressure cv-mp --observation-length 200
sumo-mp scenario.sumocfg --pressure pw --upstream-observation-length 200 --downstream-observation-length 100
```

Python 和 JSON 控制器使用 `observation_length`、`upstream_observation_length`、
`downstream_observation_length`。参数为有限正数或 `None`（JSON 为 `null`）。
仅适用于自动或预编译的 logical topology，不适用于显式 `edge` 模式。
有效距离不超过原逻辑路段长度，不修改路网、路段 ID 或转向关系。同一逻辑路段的上下游
观测视图相互独立，可以重叠。距离沿参考 edge 累积，遵循现有内部连接与侧向出入口处理规则，
而非欧氏距离。

Q/Halt-Q 仅统计视图内车辆；长度加权采用实际有效长度。PW-MP 按虚拟边界重新归一化位置。
CV-MP 从车辆首次被观测进入相应视图的仿真步开始计时，自由流旅行时间按截取的各 edge
分段计算；首次观测已在范围内时从该步开始计时。若显式标定完整路段自由流时间，按名义
分段自由流时间比例分配标定值。到达率、转向比例、VT-MP 负荷、物理储车空间、服务率及公交
停站资格仍使用原有完整路段定义。有限空间观测压力不一定继承完整状态的稳定性保证。

实际截取启用时，自定义聚合估计器可读取 `ObservationContext` 的 `upstream_vehicles`、
`downstream_vehicles`、`upstream_link_lengths`、`downstream_link_lengths`；否则这些字段为 `None`。
原有 `vehicles` 和 `link_lengths` 仍为完整路段输入。自定义聚合估计器替换对应侧的计算，
应自行选择需要的观测视图；逐车压力及优先权重函数接收对应侧转换后的状态。
可通过 `controller.diagnostics['observation_regions']` 检查实际截取范围和名义自由流时间。

### 路网与服务率选项

| 选项 | 说明 | 默认值 |
|---|---|---|
| `--topology <TYPE>` | `auto` 自动逻辑路段或 `edge` 物理 Edge | `auto` |
| `--min-logical-link-length <FLOAT>` | 扩展信号邻接短逻辑路段（m）；0 禁用 | 25 |
| `--short-signal-lane-warning-length <FLOAT>` | 短物理进口车道告警阈值（m）；0 禁用 | 5 |
| `--service-model <TYPE>` | `auto`、`nominal`、`head-adjusted`、`effective` | `auto` |
| `--service-weighting <TYPE>` | `total` 总服务率或 `lane-average` 车道平均 | `total` |
| `--saturation-flow <FLOAT>` | 名义车道饱和流率（veh/h） | 1800 |
| `--no-storage-correction` | 禁用独立的 VT 下游储车空间间隔约束 | 关闭 |
| `--no-receiving-correction` | 禁用有效服务率的下游接收空间修正 | 关闭 |
| `--no-discharge-feedback` | 禁用有效服务率的实际放行反馈 | 关闭 |

`auto` 对 Q/Halt-Q 使用名义服务率，对 PW/CV-MP 在有车道标定时使用有效服务率。
有效服务率考虑队首车辆、实际放行与下游可用空间。独立的 VT 间隔约束使用名义服务率，不改变压力定义。详见[服务率模型](service-model.md)。
无需启动 SUMO 即可检查拓扑：

```sh
sumo-mp-topology scenario.sumocfg --output topology.json
```

短路段扩展沿合法连接且无歧义的主路进行，不跨越受保护的信号边界，不强制合并存在歧义的路段。
极短物理车道只告警，不自动修复原始 SUMO 路网。

## Python API 与配置文件

```python
from sumo_mp import MPController

controller = MPController('scenario.sumocfg', pressure='cv-mp',
                          timescale='fixed', decision_interval=15)
controller.run(control_start=900, control_end=4500)
```

接入已有 TraCI 连接时，先调用 `initialize(traci)`，在每次 `traci.simulationStep()` 前调用 `update()`，
结束时先调用 `close()` 再关闭 TraCI。不要让两个控制器同时写入同一信号灯。
在初始化时指定控制时段即可实现软交接。参见[示例](../../examples/README.md)。
数据型 JSON 配置使用 `sumo-mp --config experiment.json` 执行。参数名与 Python API 一致，相对路径以 JSON 所在目录为基准。

## 输出

| 选项 | 输出 |
|---|---|
| `--log decisions.csv` | 决策记录：时间、相位、间隔、负荷等 |
| `--topology-report topology.json` | 物理—逻辑路段映射、扩展和告警 |
| `--capacity-report <PATH>` | 车道/转向服务率报告 |
| `--profile profile.json` | 耗时和操作计数 |
| `--diagnostics-dir <DIR> --diagnostic signals` | 信号状态事件（`signals.jsonl.gz`） |
| `--diagnostic control_window` | 交接事件（需要诊断目录） |

可重复指定 `--diagnostic`；完整分组见 `sumo-mp --help`。[完整命令行参考](../cli-reference.txt)。
不同实验请使用独立输出位置。SUMO 标准输出可在原 `.sumocfg` 或 Python `sumo_args` 中配置。

## 计算效率

正式实验建议使用无界面模式。`--reader auto` 在本软件管理的 TraCI 连接上使用批量订阅，其他情况使用直接读取。
仅在订阅由本软件管理时显式启用 `--reader subscription`。无需保存决策的 Python 实验可设置 `retain_records=False`。
按需开启详细诊断。libsumo 可避免 TraCI socket 往返通信，但应独立验证控制结果及运行效率。

## 适用范围与限制

- 左右侧通行路网的近侧渠化转向已通过静态回归核查；左行路网闭环运行及特殊信号结构仍需专项验证，NEMA 暂不支持软交接。
- 不支持控制时段内的原程序外部切换或并发信号写入；原程序变化可能推迟接管。
- 部分观测下，未知队首和下游空间需要估计或回退规则，样本车辆不是全体车辆计数。
- 仿真清空设置与下游空间估计不构成实际信号安全认证，也不能保证完全避免溢出。请先核查路网及标定参数。

## 参考资料

- [SUMO 信号灯文档](https://sumo.dlr.de/docs/Simulation/Traffic_Lights.html)
- [TraCI 文档](https://sumo.dlr.de/docs/TraCI.html)
- [CV-MP 论文](https://doi.org/10.1016/j.trb.2025.103387)
- [VT-MP 预印本](https://arxiv.org/abs/2610.32280)
