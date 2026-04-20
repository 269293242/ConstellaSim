# SatNetSim

Python/SimPy simulator for baseline and intermediate LEO satellite-network experiments.

## Overview

SatNetSim models packet-level communication over a simplified LEO constellation with explicit ground stations. The current platform is intended for controlled experiments, visualization, and baseline comparisons. It is not a high-fidelity orbital or RF digital twin.

Scope:
- LEO-only scenarios
- explicit constellation structure
- active ground-station endpoints
- topology-aware ISL and GSL eligibility
- baseline differentiated ISL/GSL channel model
- LeoRouting and LeoSlottedMac as the active routing and MAC path
- deterministic and randomized execution modes
- topology/process visualization and experiment-oriented outputs

## Current Capabilities

- configurable constellation geometry: planes, satellites per plane, altitude, inclination, RAAN spacing, phase spacing
- configurable ground-station layouts: ring, manual, corner, clustered, center-plus-edge
- reusable geometry presets including `compact_two_plane`, `dense_gsl_demo`, and `asymmetric_ground_demo`
- active packet delivery for:
  - `satellite->satellite`
  - `satellite->ground_station`
  - `ground_station->satellite`
- topology-aware connectivity metrics
- experiment runner with JSON and CSV export
- optional dynamic visualization with GIF and static snapshot output

## Installation

Core runtime:

```bash
python -m pip install -r requirements-core.txt
```

Optional visualization dependencies:

```bash
python -m pip install -r requirements-optional.txt
```

Install everything:

```bash
python -m pip install -r requirements.txt
```

Notes:
- `requirements-core.txt` is sufficient for simulation runs and batch experiments.
- `requirements-optional.txt` is needed for matplotlib/Pillow-based visualization.
- On headless systems, use a non-interactive backend such as `MPLBACKEND=Agg`.

## Quick Start

Deterministic single run:

```bash
python main.py --mode deterministic --duration-us 1000000 --seed 2025 --geometry-preset dense_gsl_demo
```

Visualization demo:

```bash
python main.py --mode deterministic --duration-us 400000 --seed 2025 --geometry-preset compact_two_plane --visualize --visualize-headless --visualize-output-dir vis_results/demo_compact
```

Batch experiment:

```bash
python -m experiments.run_experiments --mode randomized --geometry-preset dense_gsl_demo --durations-us 1000000 --seeds 17,42,101,202 --slot-durations-us 6000 --output vis_results/batch/batch_metrics.json --csv-output vis_results/batch/summary.csv
```

## Official baseline experiments

**Deterministic baseline.** Stable reference run for the current LEO baseline under a fixed workload.

```bash
python main.py --mode deterministic --duration-us 1000000 --seed 2025 --geometry-preset dense_gsl_demo --output vis_results/baseline_deterministic.json
```

**Randomized baseline.** Stochastic counterpart of the same baseline configuration for replicate-based evaluation.

```bash
python -m experiments.run_experiments --mode randomized --geometry-preset dense_gsl_demo --durations-us 1000000 --seeds 17,42,101,202 --slot-durations-us 6000 --output vis_results/baseline_randomized/batch_metrics.json --csv-output vis_results/baseline_randomized/summary.csv
```

**Slot-duration sweep.** Recommended sensitivity study for the current `LeoSlottedMac` baseline.

```bash
python -m experiments.run_experiments --mode randomized --geometry-preset dense_gsl_demo --durations-us 1000000 --seeds 17,42,101,202 --slot-durations-us 5000,6000,8000 --output vis_results/slot_sweep/batch_metrics.json --csv-output vis_results/slot_sweep/summary.csv
```

**Geometry preset comparison.** Repeat the same randomized baseline across `compact_two_plane`, `sparse_multi_plane`, and `asymmetric_ground_demo` to compare geometry-dependent behavior.

```bash
python -m experiments.run_experiments --mode randomized --geometry-preset asymmetric_ground_demo --durations-us 1000000 --seeds 17,42,101,202 --slot-durations-us 6000 --output vis_results/geometry_asymmetric/batch_metrics.json --csv-output vis_results/geometry_asymmetric/summary.csv
```

## Recommended Demo Scenarios

- `compact_two_plane`
  Tight two-plane geometry suited to simple topology inspection and static figures.

- `dense_gsl_demo`
  GSL-heavy configuration suited to baseline satellite/ground comparisons and slot-duration experiments.

- `asymmetric_ground_demo`
  Spatially uneven space-ground geometry suited to geometry-sensitive routing and visibility studies.

Example:

```bash
python main.py --mode deterministic --duration-us 400000 --seed 2025 --geometry-preset dense_gsl_demo --visualize --visualize-headless --visualize-output-dir vis_results/dense_gsl_demo
```

## Experiment Workflow

Official experiment entrypoint:

```bash
python -m experiments.run_experiments [options]
```

Common controls:
- `--mode deterministic|randomized`
- `--seeds 17,42,101`
- `--durations-us 1000000,2000000`
- `--slot-durations-us 5000,6000,8000`
- `--geometry-preset dense_gsl_demo`
- `--satellite-counts 10,12`
- `--plane-counts 2,3`
- `--output path.json`
- `--csv-output path.csv`
- `--regression`

Typical outputs:
- per-run JSON summaries from the experiment runner
- flat CSV summaries for tables and plotting
- optional PNG plots from follow-on analysis scripts
- `satnetsim_topology.gif` and `topology_snapshot.png` from `main.py --visualize`

Interpretation note:
- seeds are replicate runs, not physical control parameters
- summarize across seeds when evaluating randomized experiments
- use slot duration, geometry preset, or satellite count as actual sweep variables

## Metrics

The current runner exports:
- generated and arrived packets
- PDR
- average end-to-end delay
- average MAC delay
- total throughput (aggregate delivered packet rate over simulation time)
- average packet throughput (mean delivered-packet `packet_length / delivery_time`)
- delivered data bits
- average, minimum, and maximum hop count
- hop-count distribution
- control, ACK, and data transmission counts
- control-overhead proxy (`control_packet_tx_count / arrived_packets`)
- collision count
- topology-aware connectivity metrics
- per-flow summaries for the three active flow types

Per-flow metrics include:
- generated and arrived packets
- generated and delivered bits
- PDR
- average delay
- aggregate/total throughput over simulation time
- average packet throughput
- average, minimum, and maximum hop count

These packet-level throughput fields are computed from the simulator's current
packet lengths, which include protocol headers. They should be interpreted as
delivered traffic rates, not pure application-payload goodput.

Compatibility note:
- `satellite_count` is the preferred field in current outputs
- `number_of_drones` remains as a temporary compatibility alias

## Repository Structure

Active runtime path:
- `main.py`
- `experiments/`
- `simulator/`
- `entities/`
- `routing/leo/`
- `mac/leo_slotted_mac.py`
- `mobility/`
- `phy/`
- `visualization/`
- `utils/config.py`

## Architecture

High-level execution path:

```text
main.py / experiments.run_experiments
  -> experiments.harness
    -> simulator.Simulator
      -> SatelliteNode + GroundStation
        -> LeoRouting
        -> LeoSlottedMac
        -> PHY/channel helpers
      -> simulator.Metrics
      -> optional visualization.SimulationVisualizer
```

Visualization and experiment analysis serve different purposes:
- `visualization/` is for topology/process inspection and presentation
- `experiments/` is the quantitative path for JSON/CSV-based analysis

## Limitations

SatNetSim is currently a baseline/intermediate platform. In particular:
- only LEO scenarios are supported
- orbital motion is simplified and local-frame based
- the ISL/GSL channel model is intentionally simple
- there is no Doppler, weather, beamforming, antenna pattern, or SGP4/TLE support
- ground stations are baseline endpoints rather than a full gateway framework

## License

This project is released under the MIT License.
