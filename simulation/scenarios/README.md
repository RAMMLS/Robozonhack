# Scenarios

Executable scenario files live in:

`ros2_ws/src/robozon_conveyor_sim/config`

- `scenario_baseline.yaml` - nominal 60 Hz flow, 0.45 m/s belt speed.
- `scenario_stress.yaml` - dense flow for jam, late decision and missed-filter
  checks.

Typical experiment questions:

- Does increasing `belt_speed_mps` create late decisions before a target filter stage?
- Does increasing `spawn_rate_per_min` increase `jam_count`?
- Does actuator latency leave enough distance before the item leaves its stage?
- Does `roller_steer_rate_radps` let the long rollers reach 45 degrees in time?

For a quick CSV sweep:

```powershell
scripts\run_parameter_sweep.ps1 -Speeds "0.35,0.45,0.55" -Rates "18,24,36,48"
```
