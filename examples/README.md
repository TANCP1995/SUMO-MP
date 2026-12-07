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
