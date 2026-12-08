# 381 2.0 moving-opponent MPPI snapshot

The [December 8 field trial](../../../results/381_mppi_20261208/) completed a right-side pass and stopped during the final return. This export supports standalone planner replay. Running the full controller on the car requires the commissioned ROS 2 Foxy installation, controller dependencies and vehicle supervisor.

## Changes in this trial

- MPPI initializes its steering prediction from the applied-command steering estimate and penalizes yaw-rate error relative to the path. The curvature-dependent speed schedule targets 0.90 m/s² lateral acceleration.
- The return check uses the ego pose at the LiDAR scan time and the lead's observed longitudinal extent. Fresh fitted lead velocity takes precedence over the straight-route speed prior.
- A straight lead track with no fitted body footprint uses its latest LiDAR hull, translated along the lane. This removes the enlarged fallback box used when the lead stops receiving throttle and its coast speed is uncertain.

`controller_sources/` contains the MPPI bridge, execution adapter, integration and cost patches, and the patched MPPI kernel used on the car. `planner_src/` is the dependency closure of the native planner probe, with release-local links materialized. The offline fixture contains a route and sampled map clearance grid.

## Non-actuating planner replay

From this directory, with a C++14 compiler, Eigen3 and jsoncpp installed:

```bash
mkdir -p bin
g++ -std=c++14 -O2 -ffp-contract=off -I/usr/include/eigen3 \
  planner_src/generic_probe.cpp -ljsoncpp -o bin/generic_probe
python3 -m unittest -v test_straight_lead_footprint
python3 - <<'PY'
import json
import subprocess
from pathlib import Path

fixture = Path("profile/field_replay.json")
run = subprocess.run(
    ["bin/generic_probe", "profile/assets.json"],
    input=json.dumps(json.loads(fixture.read_text())) + "\n",
    text=True, capture_output=True, check=True,
)
result = json.loads(run.stdout)
assert result["valid"], result
print("Recorded MPPI rollout accepted")
PY
```

The replay preserves the previously rejected MPPI rollout and its full set of scan occupancies. The recorded pre-fix rejection involved the front car's fallback box. Raw vehicle logs are archived on the Jetson. The field results include their hashes.
