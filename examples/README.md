# Examples / 使用示例

These examples use your own existing `scenario.sumocfg` and its original files.
They do not bundle third-party network or demand data. Place the scenario next
to the example (or change the path). For JSON paths are relative to the JSON file.

- `quickstart.py`: managed run / 软件包启动与管理仿真。
- `external_traci.py`: existing connection / 接入已有 TraCI 连接。
- `experiment.json`: portable configuration / JSON 配置。

Run `python quickstart.py` or `sumo-mp --config experiment.json` from this folder.
The optional time window is relative to initialization. Change the end time to
suit your demand and allow the native controller to resume after soft release.

For candidate-phase turning estimates, add `"turning_model": "movement"` and
`"turning_mode": "discharge"` to the JSON `controller` object, or pass the same
keyword arguments to `MPController`. The default remains `link` / `historical`.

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
