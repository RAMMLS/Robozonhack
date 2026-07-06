# Metrics

The simulation tracks metrics needed to defend engineering choices:

- `processed_count` - completed items.
- `active_count` - items currently on the conveyor.
- `throughput_per_hour` - simulated throughput.
- `average_cycle_time_s` - average time from spawn to exit.
- `roller_rpm` - derived from belt speed and roller diameter.
- `jam_count` - detected close-gap blocking events.
- `late_decisions` - items reaching their target filter stage before the decision is ready.
- `missed_filters` - classified items that reached fallback exit without being filtered.
- `route_b`, `route_c`, `route_d` - route distribution.

The ROS node publishes these values on `/robozon/conveyor/metrics` as JSON.
