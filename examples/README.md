# Examples / 使用示例

These examples use your own existing `scenario.sumocfg` and its original files.
They do not bundle third-party network or demand data. Place the scenario next
to the example (or change the path). For JSON paths are relative to the JSON file.

- `quickstart.py`: managed run / 软件包启动与管理仿真。
- `external_traci.py`: existing connection / 接入已有 TraCI 连接。
- `experiment.json`: portable configuration / JSON 配置。
- `scenarios.py`: generated single intersection, corridor and grid with low/medium/high demand /
  自动生成单交叉口、干道、小型路网及低/中/高三级需求。
- `demo.py`: fixed-time versus SUMO-MP on those scenarios / 在上述场景对比固定配时与 SUMO-MP。

Run `python quickstart.py` or `sumo-mp --config experiment.json` from this folder.
The optional time window is relative to initialization. Change the end time to
suit your demand and allow the native controller to resume after soft release.

For candidate-phase turning estimates, add `"turning_model": "movement"` and
`"turning_mode": "discharge"` to the JSON `controller` object, or pass the same
keyword arguments to `MPController`. The default remains `link` / `historical`.

## Generated scenarios / 生成的测试场景

`scenarios.py` and `demo.py` need only SUMO (netconvert, netgenerate; included
with `pip install "sumo-mp[sumo]"`) and no scenario files. Every network,
signal program and demand file is generated.

| Scenario | Signals | Features |
|---|---:|---|
| `single` | 1 | Four legs; left-turn bays and a protected left phase on the major road |
| `corridor` | 5 | Arterial at unequal spacing; left-turn bays on the arterial, shared lanes and permissive lefts on side streets |
| `grid` | 9 | 3 × 3 grid with turn lanes and protected left phases |

Demand consists of origin-destination flows between the fringe, heavier on the
west-east road, with an off-peak/peak/off-peak profile. `--demand low|medium|high`
selects a calibrated multiplier (`DEMAND_LEVELS`); `--scale` sets any multiplier.

```sh
python scenarios.py corridor --demand high --output corridor_results
sumo-mp corridor_results/corridor.sumocfg --pressure cv-mp
python demo.py --scenario corridor --demand low medium high
```

`demo.py` runs the native fixed-time programs and the selected SUMO-MP methods
on the same demand and prints SUMO trip statistics. A run of one scenario at one
demand level takes about one to two minutes. The results come from one seed on
synthetic demand; use them to check a setup, not as a benchmark.

## Passenger and transit examples / 乘客与公交优先示例

- `occ.json`: length-normalized Q with a shared upstream mean.
- `eocc.json`: the same configuration with new upstream stop/distance eligibility.
- `transit.json`: CV travel-time state with individual upstream weights.

Run `sumo-mp --config transit.json` (or either of the other files). The example
occupancy values are illustrative (private car 2, bus/tram minimum 20), not
calibrated passenger loads. Change `scenario.sumocfg` and the weights for your
application. For partial observation, add `"observation": "subset"` and
`"vehicle_types": ["CV", "bus", "tram"]` to the controller with the **actual
SUMO type IDs** from your input. Add `"timescale": "variable"` for VT-MP.
The package-native examples retain existing length normalization and
nonnegative pressure; they do not implement mTransit-MP state correction.

使用上述 JSON 时，请替换场景路径及实际载客权重。部分观测必须指定场景中
真实的车辆类型 ID；上述类型名仅为示例。
