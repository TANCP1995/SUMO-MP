# SUMO-MP 使用说明

## 概述

SUMO-MP 是面向 SUMO 微观仿真的 Max-Pressure 信号控制 Python 软件包。
它读取现有 SUMO 路网与车辆观测数据，自动构建逻辑路段（Logical Link）和转向关系，
通过 TraCI 或 libsumo 控制指定信号灯。不修改原始路网、需求、车辆路径或车辆动力学模型。

## 安装

需要 Python 3.10 或更高版本，并[单独安装 Eclipse SUMO](https://sumo.dlr.de/docs/Installing/index.html)。SUMO-MP 不负责安装 SUMO 可执行文件。请使用与 SUMO 版本兼容的 TraCI 或 libsumo 接口。

**通过 PyPI 安装（推荐）：**

```sh
python -m pip install "sumo-mp[traci,vt]"
sumo-mp --version
```

可选依赖：

| 选项 | 用途 |
|---|---|
| `traci` | 连接已有 SUMO 安装的 TraCI 客户端 |
| `libsumo` | 进程内仿真接口（`--backend libsumo`） |
| `vt` | VT-MP 可变决策间隔所需的 SciPy |
| `dev` | 开发与打包工具 |

如果现有环境已具备所需接口及依赖，可直接执行 `python -m pip install sumo-mp`。使用 libsumo 后端时，可执行 `python -m pip install "sumo-mp[libsumo,vt]"`。

**升级或安装指定版本：**

```sh
python -m pip install --upgrade "sumo-mp[traci,vt]"
python -m pip install "sumo-mp[traci,vt]==1.0.8"
```

为保证实验可复现性，除 SUMO-MP 版本外，还应记录 SUMO、Python 和接口版本。

**其他安装方式：**

从 [GitHub Releases](https://github.com/TANCP1995/SUMO-MP/releases) 下载对应版本的 Wheel，或从已检出的源码目录安装：

```sh
python -m pip install "sumo_mp-1.0.8-py3-none-any.whl[traci,vt]"
python -m pip install ".[traci,vt]"
```

第二条命令仅用于源码目录。只有现有环境已具备全部所需依赖时才使用 `--no-deps`。软件包不包含实际实验路网或需求文件。

闭环验证环境为 SUMO/TraCI 1.26.0、Python 3.12.7。测试范围见[验证报告](../../validation/README.md)。

## 使用方法

直接传入现有 `.sumocfg` 文件。通常无需额外预处理。路网应具有有效的信号方案和候选绿灯相位。
如果初始灯态不是可接管的绿灯，使用软接管时段；`--initial-phase first-green` 仅用于零时刻空路网启动。

```sh
sumo-mp scenario.sumocfg
sumo-mp scenario.sumocfg --pressure q --length-weighted --interval 15
sumo-mp scenario.sumocfg --pressure pw --timescale variable
sumo-mp scenario.sumocfg --pressure cv-mp --gui
```

若 SUMO 既不在 PATH 中，也不在 `$SUMO_HOME/bin` 中，通过 `--binary <FILE>` 指定位置。例如 Windows：

```powershell
sumo-mp scenario.sumocfg --binary "C:\Program Files (x86)\Eclipse\Sumo\bin\sumo.exe"
```

单独的 `--` 之后的参数原样传给 SUMO，例如 SUMO 标准输出：

```sh
sumo-mp scenario.sumocfg --pressure cv-mp -- --tripinfo-output trips.xml --statistic-output stats.xml
```

### 运行摘要与错误提示

启动 SUMO 之前，`sumo-mp` 会检查配置文件、SUMO 可执行文件、`--gui` 所需的图形显示，
以及所选选项需要的可选 Python 软件包（`traci`、`libsumo`，VT-MP 需要 SciPy）。
安装和配置错误以一行说明加修改建议的形式给出；`--traceback` 显示完整的 Python 调用栈。
退出码：成功为 0，安装或配置错误为 2，运行中 SUMO 或控制器出错为 1。

运行结束后输出一行摘要：受控信号灯数、决策次数、相位切换次数、仿真时间范围和实际耗时。
若没有产生任何决策（例如需求在 `--control-start` 之前已结束），会给出警告。`--quiet` 关闭摘要。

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
| `--backend <TYPE>` | `traci`、`libtraci` 或 `libsumo`（见[计算效率](#计算效率)） | `traci` |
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
| `--clearance-mode <TYPE>` | 固定或继承离开相位的原始清空时间（`fixed`/`inherit`） | `fixed` |
| `--clearance-scope <TYPE>` | 保留搭接绿灯（`departing`）或旧版全路口清空（`intersection`） | `departing` |
| `--yellow <FLOAT>` | 固定模式黄灯时间（s） | 3 |
| `--all-red <FLOAT>` | 固定模式全红时间（s） | 1 |
| `--switching-loss <FLOAT>` | 等效服务损失时间（s），非物理清空时间 | max(0, 黄灯+全红−0.5) |
| `--min-green-time <FLOAT>` | 最小连续绿灯时间（s） | 1 |
| `--max-green-time <FLOAT>` | 最大连续绿灯时间（s） | 未设置 |

默认最大绿灯约束在常规决策时检查；`--constraint-policy strict-green` 可在最大绿灯截止时触发决策。
默认黄灯和全红时间是仿真参数，不代表真实路口安全认证。

### 继承原始相位的清空时间

```sh
sumo-mp scenario.sumocfg --clearance-mode inherit --pressure cv-mp
sumo-mp scenario.sumocfg --clearance-mode inherit --timescale variable
```

Python API 为 `MPController(clearance_mode="inherit")`，JSON 中在 `controller`
内设置 `"clearance_mode": "inherit"`。默认 `fixed` 保留原有固定黄灯、红灯清空时长；清空范围独立配置。

初始化时读取当前原始信号程序，沿显式 `next` 或默认循环顺序，从每个编译后的绿灯相位
提取后续黄灯及全红阶段的标称时长。同类连续阶段累加；没有独立全红阶段时全红时间为零。
清空时间由离开的绿灯相位决定，与 MP 选择的目标相位无关；保持相位不产生清空时间。
信号状态仍由实际旧、目标绿灯状态按选定清空策略生成，不直接复制原始黄灯状态。
重复绿灯状态和分支路径必须具有一致的时长。需要清空的多相位程序缺失黄灯、无法识别的阶段、
与仿真步长不对齐的时长或存在歧义的路径，在执行控制之前报错，不自动回退。

离开相位的等效服务损失默认为 `max(0, 黄灯+全红−0.5)`。
`switching_loss` 可覆盖等效损失，但不改变物理清空时长；`selection_loss` 独立覆盖评分损失。
VT-MP 使用 `flow_window`（默认300 s）内已完成的 MP 相位切换的次数加权平均损失，
无记录时取编译后各相位损失的算术平均。原始控制期间的切换、保持相位及未完成的切换均不计入；已完成的直接切换按零损失计入。
相位评分和存储修正使用当前离开相位的损失，而不是 VT 平均损失。
必要时提高 VT 计划间隔下界至满足物理清空及原有绿灯下界的最小网格值。
若固定决策间隔或 VT 最大间隔不足以容纳清空及绿灯，则初始化时报错。

`controller.diagnostics['inherited_clearances']` 提供各相位的清空时间和等效损失。
继承模式的决策日志额外记录选定动作的黄灯、全红、离开相位损失、窗口内切换次数及 VT 下界。
`switching_loss` 在 VT 模式下表示用于时间尺度计算的平均损失，在固定时间尺度下表示离开相位损失。

本功能继承标称时长，并非继承完整的感应式清空逻辑或相位对专属安全清空矩阵。
原始时长可能仅适用于原计划后继相位，任意 MP 相位切换仍需独立安全验证。
原 VT-MP 稳定性结论不自动适用于滚动平均损失的近似机制。

### 搭接相位与清空范围

默认 `clearance_scope="departing"`：对于切换前后均为绿灯的信号索引，黄灯及红灯清空期间
均保留原来的 `G`/`g` 优先权，目标相位开始时才更新；不变的 `s`（停车后通行）也保留。
只有退出的 `G`/`g` 先变黄灯再变红灯，新放行信号在清空结束前始终为红灯。例如黄灯3 s、
红灯清空2 s时，`GGr -> rGG` 执行 `yGr` 3 s、`rGr` 2 s，再进入 `rGG`。
如果没有任何原有通行权限被撤销，可直接进入合法目标相位，无清空；发生变化的 `s` 保守处理。

使用 `--clearance-scope intersection`（Python/JSON: `clearance_scope="intersection"`）
恢复原来的清空机制，包括全路口全红和 G/g 优先权变化时的中断。
与 `clearance_mode="fixed"` 组合时恢复 v1.0.3 的信号执行行为。两种范围策略均可与固定或继承时长组合。

评分时，仅在旧相位可维持目标相位完整服务能力时免除连续交通流的损失折扣；优先权变化或车道集合变化
导致目标服务率提高时，保留保守的交通流级折扣。存储修正对仍有放行的交通流不扣减完整切换损失。
继承模式的 VT-MP 将完成的直接切换按零损失纳入平均；固定模式仍采用配置的等效损失进行时间尺度计算。
新策略决策日志记录 `direct_transition`、实际 `clearance_yellow`、`clearance_all_red`（红灯清空时长）和 `actual_switching_loss`。

局部清空假设编译后的绿灯相位合法且共同通行权限可在清空期间保持。继承模式只提取支持的原始方案标称时长，
不重建逐交通流安全清空矩阵、难以与绿灯相位区分的原始局部红灯清空阶段或 NEMA 双环屏障控制。
明确需要全路口全红的路口使用 `intersection`。任意 MP 切换和安全清空要求仍需独立验证，不构成真实路口安全认证。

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
| `--turning-model {link,movement}` | 转向比结构 | link |
| `--turning-mode {historical,instantaneous,discharge}` | 转向比估计模式 | historical |
| `--sample-penetration <FLOAT>` | 已知且具有代表性的样本比例 (0, 1] | 未设置 |
| `--vehicle-weighting <TYPE>` | `none` 不加权或 `passengers` 人数加权 | `none` |
| `--vehicle-weight-scope <TYPE>` | `both` 上下游、`upstream` 仅上游或 `upstream-mean` 共享上游平均权重 | `both` |

```sh
sumo-mp scenario.sumocfg --pressure cv-mp --observation subset --vehicle-type CV
sumo-mp scenario.sumocfg --vehicle-weighting passengers --vehicle-weight-scope upstream
```

车辆类型 ID 由 SUMO 需求文件定义。部分观测的 VT-MP 默认只能使用样本到达流率；
如已知代表性渗透率，或提供自定义到达估计器，则可估计全体到达流率。
人数权重默认优先采用正的车载人数，否则采用精确车辆类型或车辆类别的备用权重（默认小汽车 1、公交 15、有轨电车 30，未知类别 1）。固定权重优先于所有其他值；无固定值时，依次使用有效实测人数、备用权重，再应用可选的最小权重。同一级别内，精确类型优先于类别。`zero_person_count_is_known=True`（或 `--zero-person-count-is-known`）可将报告的零人数作为真实观测。

| 新增 CLI 参数 | 含义 |
|---|---|
| `--vehicle-fixed-class-weights`、`--vehicle-fixed-type-weights` | 类别/类型固定权重，JSON 映射 |
| `--vehicle-minimum-class-weights`、`--vehicle-minimum-type-weights` | 非固定权重的下限，JSON 映射 |
| `--vehicle-unknown-weight` | 无类型或类别映射时的备用权重，默认 1 |

`both` 在上下游分别采用单车权重；`upstream` 仅上游采用单车权重；`upstream-mean` 将目标 movement 的有效上游观测车辆权重取算术平均，同一个均值用于该 movement 的上游状态与下游状态。没有有效上游样本时，两侧有效状态为零。共享的原始下游状态不变；合并 movement 时先汇集车辆再计算平均值。Python 可通过 `vehicle_weight` 提供单车权重；新增固定、最小和未知权重参数只适用于内置乘客权重模型。`upstream-mean` 支持单车状态自定义函数，不与自定义整体状态估计器或压力模型组合。

### 公交参与机制与优先控制

默认保留原有停站感知行为。设置 `--transit-eligibility after-stop`（Python 为 `transit_eligibility="after-stop"`）启用新上游参与机制。新机制默认同时检查停站条件、下一信号灯及转向匹配关系和距离限制，距离阈值为车道限速 × 前视时间 × 距离系数。距离限制开启时，缺失或不匹配的下一信号灯不能满足条件。公交停站不重置逻辑路段累计行程时间，也不扣除停站时间；不修改物理车辆数、服务率、到达率和储车空间。下游保留原停站判定。未启用新策略的旧配置不会增加距离限制。

| 参数 | 含义 / 新机制内部默认值 |
|---|---|
| `--transit-distance-mode` | `decision-horizon`（默认）、`fixed`、`none` |
| `--transit-max-distance` | 固定阈值（m），单独指定时自动采用 fixed |
| `--transit-distance-factor` | 正距离系数，默认 1 |
| `--transit-lookahead-seconds` | 默认名义决策间隔，VT 也使用名义间隔 |
| `--transit-departure-lead-time` | 可选的提前参与时间，默认 0 s |
| `--no-transit-stop-aware` | 关闭原有停站感知 |

提前参与依据可观测的剩余停站时间及相关最后一个站点，仅表示预测而非保证。Python 可传入 `transit_eligibility(ctx)`，通过只读 `TransitContext` 返回最终上游参与系数 0/1。

| 配置 | `pressure` | `length_weighted` | `vehicle_weight_scope` | 公交参与配置 |
|---|---|---|---|---|
| OCC 型 | `q` | `True` | `upstream-mean` | `transit_stop_aware=False` |
| eOCC 型 | `q` | `True` | `upstream-mean` | `transit_stop_aware=True`、`transit_eligibility="after-stop"` |
| Transit-MP | `cv-mp` | `False` | `upstream` | `transit_stop_aware=True`、`transit_eligibility="after-stop"` |

三种配置均启用 `vehicle_weighting="passengers"`。OCC/eOCC 使用本软件已有长度归一化和非负压力，并非逐项复刻原论文。部分观测时使用 `observation="subset"` 和场景中确切的联网车辆及公交 `vehicle_types`；本版不包含 mTransit-MP 的状态修正，也不推断未观测车辆状态。

参见[车辆权重](../passenger_weights_phase2.md)、[公交参与机制](../transit_eligibility_phase1.md)和[配置示例](../../examples/README.md)。

### 转向比例估计

默认 `turning_model="link", turning_mode="historical"` 保持 v1.0.4 原有行为。支持以下五种组合：

| 模型 | 模式 | 含义 |
|---|---|---|
| `link` | `historical`（默认） | 路段级滚动历史转向比 |
| `link` | `instantaneous` | 当前观测的路段级转向比 |
| `movement` | `historical` | 滚动历史条件转向比 |
| `movement` | `instantaneous` | 当前观测的条件转向比 |
| `movement` | `discharge` | 基于候选相位放行意图筛选的条件转向比 |

`movement` 模型估计从 `(a,b)` 至 `(b,c)` 的条件转向比。`historical` 对每次完整逻辑路段
访问只记录一次进入事件；动态改道时修正未过期事件，保留原时间戳。已知行程终止使用
`(b,None)`。`instantaneous` 使用当前车辆数而非压力权重。无瞬时样本时回退至历史转向比；
无条件历史样本时回退至接收路段历史分布及原有均匀拓扑先验。

```sh
sumo-mp scenario.sumocfg --turning-model movement --turning-mode historical
sumo-mp scenario.sumocfg --turning-model link --turning-mode instantaneous
sumo-mp scenario.sumocfg --turning-model movement --turning-mode discharge
```

`discharge` 仅与 `movement` 组合。按物理进口车道的服务份额、有效绿灯、车辆位置及排队密度
（`jam_density`，veh/m/lane）判断预计放行样本；共享车道及多目标连接不重复分配服务预算。
移动样本需能按当前速度在候选决策间隔内到达停车线。考虑严格绿灯上限和 VT 储车约束缩短后的
候选间隔。部分观测时，未知的潜在放行量通过历史条件转向比分配；全观测时不把未使用的潜在
服务能力虚构为车辆。没有有效意图时自然回退历史分布，不另设融合超参数。

该模式是基于容量的放行意图筛选，不是精确放行预测：目前仅逐车筛选当前位于实际受控进口
物理车道的车辆；尚未逐车预测未来到达、换道、复杂排队间隙以及仍在上游合并物理路段的车辆。
保持原有潜在服务能力评分、负荷估计和储车约束的语义不变，仅改变压力计算中的转向比。
状态及候选相位相关转向比不直接继承固定转向概率的稳定性证明。
`discharge` 暂要求 `movement_separate` 及物理车道服务模型，不与聚合 `service_rates` 或自定义
压力/服务提供器组合。原有 `turn_ratios` 和 `turning_estimator` 接口保留在默认模式中。
`turns` 诊断输出条件行、各候选相位转向行、车道预算及已知/未知车辆量；`pressure` 输出候选相位压力。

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
结束时先调用 `close()` 再关闭 TraCI。`summary()` 返回受控信号灯数、决策次数、相位切换次数和仿真时间范围。
不要让两个控制器同时写入同一信号灯。
在初始化时指定控制时段即可实现软交接。参见[示例](../../examples/README.md)。
数据型 JSON 配置使用 `sumo-mp --config experiment.json` 执行。参数名与 Python API 一致，相对路径以 JSON 所在目录为基准。
[Python API 参考（英文）](../en/api.md)列出全部构造参数及其默认值和对应命令行选项、方法和扩展接口。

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
不同实验请使用独立输出位置。SUMO 标准输出可在原 `.sumocfg`、命令行 `--` 之后或 Python `sumo_args` 中配置。

## 计算效率

部分观测模式下，订阅读取器仅订阅非样本车辆的 TypeID，并订阅样本车辆所需的交通状态字段。每步从订阅结果更新类型标签，缺失时直接查询。车辆类型变更应在 `simulationStep()` 前进行，而不是在仿真步与观测之间进行。

正式实验建议使用无界面模式。`--reader auto` 在本软件管理的 TraCI 连接上使用批量订阅，其他情况使用直接读取。
仅在订阅由本软件管理时显式启用 `--reader subscription`。无需保存决策的 Python 实验可设置 `retain_records=False`。

直接读取对每辆车、每个变量都需要一次 TraCI 往返通信。在约 5,300 辆车的 3 × 3 网格上，一小时 CV-MP 仿真
使用直接读取耗时 480 s，使用订阅 67 s，使用 libsumo 27 s（纯 SUMO 为 5 s）。在自己的循环中调用
`initialize(traci)` 和 `update()` 时，如果自己的代码不在同一连接上订阅车辆变量（对同一车辆的新订阅会替换原有订阅），
并且不在 `simulationStep()` 与 `update()` 之间修改车辆，可传入 `reader_mode='subscription'`。
按需开启详细诊断。

运行时间主要取决于仿真接口。在生成的测试场景上测得（仿真 1,800 s，种子 1，共享的 8 核 Linux 机器上两次运行的中位数；SUMO 1.28）：

| 场景 | `traci` | `libtraci` | `libsumo` |
|---|---:|---:|---:|
| 3 × 3 网格，CV-MP | 20.4 s | 13.3 s | 5.4 s |
| 带公交的干道，乘客加权，VT-MP | 20.3 s | 13.4 s | 6.4 s |
| 3 × 3 网格，部分观测，VT-MP | 26.6 s | 20.7 s | 14.2 s |

`libtraci` 是 SUMO 自带的 C++ TraCI 客户端（位于 `$SUMO_HOME/tools`）。它与 `traci` 一样以独立进程启动 SUMO，因此支持 `--gui`，
在上述测试中与 `traci` 的决策逐字节相同。`libsumo` 在 Python 进程内运行 SUMO（不支持图形界面），其 Python 软件包自带 SUMO，
请确认其版本与结果所对应的 SUMO 版本一致。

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
