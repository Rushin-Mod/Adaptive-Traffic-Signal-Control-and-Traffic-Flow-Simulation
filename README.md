# Adaptive Traffic Signal Control and Traffic-Flow Simulation

A Python-based traffic simulation project built around **SUMO (Simulation of Urban MObility)** and **TraCI**. The repository contains an adaptive traffic-signal controller, a separate deterministic-versus-Las-Vegas-style control experiment, and a Jupyter notebook for probability-based traffic-flow analysis.

The primary implementation reads a live SUMO traffic-light program, derives its green phases, observes lane-level traffic conditions, and updates cycle lengths and green-time allocations using Webster-based traffic-signal timing with a fuzzy-logic adjustment layer.

> **Project status:** The repository contains research/experimental implementations. The supplied files do not include a completed benchmark report or validated performance results. Simulation outcomes depend on the SUMO network, traffic demand, traffic-light ID, and local SUMO configuration.

---

## Contents

- [Project Overview](#project-overview)
- [Repository Structure](#repository-structure)
- [System Architecture](#system-architecture)
- [Primary Implementation: Adaptive Traffic Signal Control](#primary-implementation-adaptive-traffic-signal-control)
- [Traffic-Signal Timing Models](#traffic-signal-timing-models)
- [Fuzzy-Logic Green-Time Adjustment](#fuzzy-logic-green-time-adjustment)
- [Traffic Measurements and Performance Metrics](#traffic-measurements-and-performance-metrics)
- [Additional Experiment: Deterministic vs Las Vegas Control](#additional-experiment-deterministic-vs-las-vegas-control)
- [Probability Analysis Notebook](#probability-analysis-notebook)
- [Requirements](#requirements)
- [Installation and Setup](#installation-and-setup)
- [Running the Primary Simulation](#running-the-primary-simulation)
- [Running the Additional Experiment](#running-the-additional-experiment)
- [Running the Notebook](#running-the-notebook)
- [Configuration Guide](#configuration-guide)
- [Output and Visualizations](#output-and-visualizations)
- [Troubleshooting](#troubleshooting)
- [Limitations and Reproducibility Notes](#limitations-and-reproducibility-notes)
- [Research Reference](#research-reference)
- [Contributing](#contributing)
- [License](#license)

---

## Project Overview

Traffic congestion at signalized intersections is influenced by changing arrival rates, queue lengths, vehicle composition, and turning movements. Fixed-time signal plans cannot always respond to these changing conditions.

This project explores adaptive signal control through three related components:

| Component | Purpose | Main implementation |
|---|---|---|
| Real-time adaptive controller | Adjusts signal cycle length and phase green times from SUMO traffic observations | `experiments/adaptive_traffic_realtime_5_lanejunction.py` |
| Deterministic and randomized control experiment | Compares a Webster-style baseline with a randomized candidate-search strategy | `src/Las_Vegas.py` |
| Probability and queueing analysis | Generates distributions and checks probability inequalities using synthetic traffic data | `src/CSE400_plots_data.ipynb` |

The adaptive controller is the main SUMO/TraCI implementation. The other two components are separate experiments and should not be interpreted as modules already integrated into that controller.

### Main objectives

- Use live traffic information from a SUMO simulation.
- Identify green phases from the active traffic-light program.
- Estimate phase-level traffic demand.
- Calculate an optimal cycle length using Webster or Modified Webster timing.
- Allocate green time according to estimated critical flow ratios.
- Apply fuzzy-logic adjustments near the end of a green phase.
- Record traffic-performance metrics and generate plots.
- Explore randomized signal allocation and queueing-theory models in separate experiments.

---

## Repository Structure

```text
code/
├── data/
│   └── placeholder.txt
│
├── experiments/
│   ├── adaptive_traffic_realtime_5_lanejunction.py
│   ├── SIM.sumocfg
│   └── SIM DATA/
│       ├── build.bat
│       ├── run.bat
│       ├── osm.net.xml
│       ├── osm.net.xml.gz
│       ├── osm.poly.xml
│       ├── osm.poly.xml.gz
│       ├── osm_bbox.osm.xml
│       ├── osm_bbox.osm.xml.gz
│       ├── osm.sumocfg
│       ├── osm.netccfg
│       ├── osm.view.xml
│       ├── osm.bus.trips.xml
│       ├── osm.motorcycle.trips.xml
│       ├── osm.passenger.trips.xml
│       └── e2_*.xml
│
├── src/
│   ├── adaptive_traffic_realtime_5_lanejunction.py
│   ├── Las_Vegas.py
│   └── CSE400_plots_data.ipynb
│
└── requirements.txt
```

### Important files

- **`experiments/adaptive_traffic_realtime_5_lanejunction.py`** — primary adaptive SUMO controller.
- **`src/adaptive_traffic_realtime_5_lanejunction.py`** — duplicate copy of the primary controller in the supplied archive.
- **`experiments/SIM DATA/osm.sumocfg`** — SUMO configuration that references the OSM network, route/trip inputs, and polygon data in the same directory.
- **`experiments/SIM DATA/build.bat`** — Windows batch commands for generating bus, motorcycle, and passenger traffic demand using SUMO's `randomTrips.py`.
- **`experiments/SIM DATA/run.bat`** — launches the supplied OSM scenario with `sumo-gui`.
- **`src/Las_Vegas.py`** — separate randomized-control experiment.
- **`src/CSE400_plots_data.ipynb`** — synthetic probability and queueing analysis notebook.
- **`requirements.txt`** — currently empty in the supplied archive. Install the Python dependencies listed below manually.

---

## System Architecture

### Primary adaptive controller

```text
                  SUMO configuration
                         |
                         v
                  Start SUMO once
                         |
                         v
            Read traffic-light program
                         |
                         v
             Extract valid green phases
                         |
                         v
              Initialize controller
                         |
                         v
               SUMO simulation step
                         |
                         v
              Read lane-level sensors
                         |
              +----------+----------+
              |                     |
              v                     v
        Queue / passing       Turning-movement
            counts                 counts
              |                     |
              +----------+----------+
                         |
                         v
             Adaptive phase controller
                         |
             +-----------+-----------+
             |                       |
             v                       v
       Webster cycle-time      Fuzzy green-time
          calculation             adjustment
             |                       |
             +-----------+-----------+
                         |
                         v
             Update phase green times
                         |
                         v
              Continue SUMO simulation
                         |
                         v
             Collect metrics and plots
```

The SUMO process is started once by `SUMORunner.run()`. The traffic-light phases and controller are initialized after the TraCI connection has been established. This avoids a second SUMO startup during phase discovery.

### Main software components

| Component | Responsibility |
|---|---|
| `Phase` | Stores a controller phase ID, corresponding SUMO phase index, lane list, and green-time state. |
| `IntersectionConfig` | Holds signal-timing parameters such as saturation flow, lost time, cycle bounds, and minimum green time. |
| `AdaptiveTrafficController` | Computes cycle timing, updates phase durations, and records cycle metrics. |
| `FuzzyGreenAdjuster` | Computes a bounded green-time adjustment from queue, passing-rate, and remaining-time inputs. |
| `SUMORunner` | Starts SUMO, discovers phases, reads traffic data, advances the simulation, and closes TraCI. |
| Plotting functions | Generate performance and green-time allocation figures. |

---

## Primary Implementation: Adaptive Traffic Signal Control

**File:** `experiments/adaptive_traffic_realtime_5_lanejunction.py`

The primary implementation uses SUMO's TraCI interface to interact with a running traffic simulation.

### 1. SUMO initialization and phase discovery

At startup, the runner:

1. Starts either `sumo` or `sumo-gui`.
2. Connects through TraCI.
3. Reads the selected traffic light's active program.
4. Iterates through the SUMO signal phases.
5. Keeps phases whose signal state contains a green indication (`G` or `g`).
6. Maps the green signal links to their controlled lanes.
7. Creates the controller using the discovered phases.

The SUMO phase index is retained separately from the controller's phase ID. This distinction is important because the controller's phase IDs are sequential identifiers, whereas SUMO phase indices refer to positions in the traffic-light program.

### 2. Traffic observation

At each simulation step, the runner collects information for the active phase:

- **Queue length:** sum of halting vehicles on the lanes controlled by the active phase.
- **Passing rate:** based on induction-loop counts when detectors are configured; otherwise estimated from moving vehicles on the phase lanes.
- **Turning-movement counts:** estimated straight, left, and right movement counts.
- **Waiting time:** accumulated waiting time reported by SUMO for each active vehicle.
- **Travel-time estimate:** current simulation time minus the vehicle departure time.
- **Speed:** instantaneous vehicle speed, converted from m/s to km/h when recorded.

If no detector mapping is supplied, the implementation estimates passing rate from lane vehicle speeds.

### 3. Demand estimation

For each phase, the controller maintains counts for straight, left, and right movements. At the end of a complete signal cycle, these counts are converted into hourly flow estimates.

The critical lane flow ratio is calculated using:

\[
y_i = \frac{\max(q_{s,i},q_{l,i},q_{r,i})}{s}
\]

where:

- \(q_{s,i}\) is the estimated straight movement flow for phase \(i\),
- \(q_{l,i}\) is the estimated left-turn flow,
- \(q_{r,i}\) is the estimated right-turn flow,
- \(s\) is the saturation flow.

The implementation uses a default saturation flow of **1800 vehicles/hour**.

The total critical flow ratio is:

\[
Y = \sum_{i=1}^{n} y_i
\]

### 4. Adaptive cycle calculation

At the end of each complete signal cycle, the controller:

1. Calculates movement flow estimates for every phase.
2. Computes the critical flow ratio for each phase.
3. Sums the phase flow ratios.
4. Calculates the new optimal cycle length.
5. Clamps the result to the configured minimum and maximum cycle lengths.
6. Distributes effective green time among phases.
7. Updates the green-time values for the next cycle.

The two supported timing formulas are described in the next section.

---

## Traffic-Signal Timing Models

The controller supports two formula choices.

### Webster formula

The implementation uses:

\[
C_o = \frac{1.5L+5}{1-Y}
\]

where:

- \(C_o\) is the calculated optimal cycle length,
- \(L\) is total lost time per cycle,
- \(Y\) is the sum of critical flow ratios.

### Modified Webster formula

The alternative implementation uses:

\[
C_o = \frac{1.978L+5.109}{1-0.9013Y}
\]

### Cycle-length bounds

The calculated cycle is clamped to the configured range:

\[
C_{\min} \leq C_o \leq C_{\max}
\]

The default configuration is:

| Parameter | Default |
|---|---:|
| Number of phases | Detected from SUMO |
| Saturation flow | 1800 vehicles/hour |
| Lost time per phase | 3 seconds |
| Minimum cycle | 40 seconds |
| Maximum cycle | 120 seconds |
| Minimum green | 10 seconds |
| Maximum green factor | 1.30 |
| Fuzzy adjustment trigger | 15 seconds remaining |

### Green-time distribution

The effective green time is calculated as:

\[
C_e = \max(C_o-L-nG_{\min},0)
\]

The green time allocated to phase \(i\) is:

\[
g_i = \alpha_i C_e + G_{\min}
\]

with:

\[
\alpha_i = \frac{y_i}{\sum_j y_j}
\]

If the sum of flow ratios is effectively zero, the implementation uses an equal distribution across phases.

Here, \(G_{\min}\) is the configured minimum green time. The lost time and minimum-green constraints are included when distributing the cycle.

---

## Fuzzy-Logic Green-Time Adjustment

The primary controller also contains a fuzzy-logic adjustment layer implemented with **scikit-fuzzy**.

The fuzzy controller is evaluated when the active phase has less than the configured trigger time remaining. It uses three inputs:

| Input | Meaning | Universe in implementation |
|---|---|---:|
| `RQL` | Queue length | 0 to 30 |
| `PR` | Passing rate | 0 to 4 |
| `RT_CGP` | Remaining time | 0 to 15 |

The output is `EorS`, a green-time adjustment over the range approximately **-3 to +3 seconds**.

The membership functions use linguistic categories such as:

- Queue length: zero, short, medium, long.
- Passing rate: zero, low, medium, high.
- Remaining time: short, medium, long.
- Adjustment: negative medium, negative small, zero, positive small, positive medium.

The rule base combines these inputs to decide whether the active green phase should be shortened, retained, or extended.

The adjustment is applied to the phase timer and bounded by the controller's maximum-green factor. If `scikit-fuzzy` is unavailable, the code warns and the fuzzy adjuster returns zero, allowing the rest of the controller to run without fuzzy adjustments.

---

## Traffic Measurements and Performance Metrics

The primary controller records metrics at the end of each completed signal cycle.

| Metric | Description | Unit |
|---|---|---|
| Optimal cycle length | Cycle length calculated by the selected timing formula | seconds |
| Average waiting time | Mean SUMO accumulated waiting-time sample | seconds |
| Average travel time | Mean elapsed time since vehicle departure for sampled active vehicles | seconds |
| Average speed | Mean sampled vehicle speed | km/h |
| Phase green times | Green-time allocation for each phase | seconds |

The controller prints a cycle summary to the terminal and can generate the following figures:

1. **Performance plot:** optimal cycle length, average waiting time, average travel time, and average speed over completed cycles.
2. **Green-time distribution:** heatmap showing how phase green times change from cycle to cycle.

These metrics describe the samples collected by the implementation. They should not automatically be interpreted as network-wide trip statistics or as proof of improvement over a baseline.

---

## Additional Experiment: Deterministic vs Las Vegas Control

**File:** `src/Las_Vegas.py`

This is a separate experiment that compares two signal-allocation strategies using a queue-based model and SUMO observations.

### Deterministic baseline

The deterministic method:

1. Samples vehicle arrivals from Poisson distributions.
2. Estimates flow ratios using a fixed 60-second reference cycle.
3. Calculates a Webster-style cycle length.
4. Constrains the cycle to 40–120 seconds.
5. Allocates green time using the estimated flow ratios.
6. Updates queue lengths and estimates average waiting time.

### Las Vegas-style randomized candidate search

The randomized method first evaluates the deterministic baseline. It then tests a configurable number of randomized green-time candidates (default: 50).

For each candidate, it:

- Derives queue weights from the current queue state.
- Applies a queue-dependent bias.
- Samples a random adjustment factor.
- Calculates candidate queue lengths and waiting time.
- Scores the candidate using a weighted combination of average waiting time and average queue length.

The candidate is accepted only when its score is lower than the current best score and its average waiting time does not exceed the deterministic baseline's waiting time. If no acceptable candidate is found, the deterministic result is retained.

The experiment records waiting-time and queue series and generates comparison plots and numerical summaries.

> **Important implementation note:** `Las_Vegas.py` contains machine-specific configuration, including an absolute Windows path to a SUMO configuration file and a fixed traffic-light ID. These values must be changed before running it on another machine. The current `apply_control()` function sets SUMO traffic-light phase `0`; the `duration` argument is not used to change the signal program's phase duration. Treat this script as an experimental prototype rather than a drop-in version of the primary adaptive controller.

---

## Probability Analysis Notebook

**File:** `src/CSE400_plots_data.ipynb`

The notebook studies basic probability and queueing concepts using generated data. Its opening markdown explicitly notes that the data is currently random/synthetic and that accurate simulations are still pending.

The notebook includes:

1. **Poisson arrivals:** empirical PMF and CDF of vehicle arrivals.
2. **Geometric queue length:** queue-length distribution under a traffic-intensity parameter.
3. **Exponential waiting time:** waiting-time samples generated using the difference between service and arrival rates.
4. **Markov inequality:** comparison of an empirical queue-tail probability with the Markov upper bound.
5. **Jensen inequality:** numerical check of \(E[Q^2] \geq (E[Q])^2\).
6. **Risk objective:** variation of \(J=E[Q]+\beta Var(Q)\) with traffic intensity \(\rho\).

The notebook uses example traffic-intensity cases described as off-peak and peak-hour scenarios. The generated distributions are useful for illustrating the mathematical concepts, but they are not measurements extracted from the supplied OSM/SUMO scenario.

---

## Requirements

### Software

- Python 3.9 or later is recommended.
- Eclipse SUMO with `sumo`, `sumo-gui`, and TraCI tools available.
- Jupyter Notebook or JupyterLab for the analysis notebook.

### Python packages

The primary adaptive controller imports:

- `numpy`
- `matplotlib`
- `traci`
- `scikit-fuzzy` (optional for fuzzy adjustment)

The additional experiment also uses Python's standard-library `random`, `os`, and `sys` modules.

Install the Python packages:

```bash
python -m pip install numpy matplotlib traci scikit-fuzzy
```

For the notebook:

```bash
python -m pip install notebook
```

Or use JupyterLab:

```bash
python -m pip install jupyterlab
```

The supplied `requirements.txt` is empty; the commands above reflect the imports found in the supplied source files.

### SUMO environment variable

TraCI must be importable by Python. On Windows, set `SUMO_HOME` to the SUMO installation directory.

PowerShell example (adjust the path to match the local installation):

```powershell
$env:SUMO_HOME = "C:\Program Files (x86)\Eclipse\Sumo"
$env:Path += ";$env:SUMO_HOME\bin"
```

If the Python installation cannot import `traci`, add SUMO's `tools` directory to `PYTHONPATH` or install the matching TraCI Python package.

Check the installation:

```bash
sumo --version
sumo-gui --version
python -c "import traci; print('TraCI import successful')"
```

The SUMO executable and the TraCI Python package should be compatible versions.

---

## Installation and Setup

### 1. Extract the repository

Extract the project archive and open the `code` directory in VS Code or a terminal.

### 2. Create a virtual environment

Windows PowerShell:

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
```

Linux/macOS:

```bash
python3 -m venv .venv
source .venv/bin/activate
```

### 3. Install dependencies

```bash
python -m pip install --upgrade pip
python -m pip install numpy matplotlib traci scikit-fuzzy
```

### 4. Install and configure SUMO

Install Eclipse SUMO and ensure that:

- `sumo` is available on the command line.
- `sumo-gui` is available if graphical execution is required.
- `SUMO_HOME` points to the SUMO installation directory.
- Python can import `traci`.

### 5. Verify the simulation files

Before running the primary controller, verify that the selected `.sumocfg` file exists and that every network, route, and additional file referenced inside it is present at the configured relative path.

The supplied `experiments/SIM.sumocfg` references files under a sibling `../M3/2025-03-27-10-13-28/` directory, which is not included in the supplied archive. It therefore requires the original scenario files or an updated configuration.

The self-contained OSM scenario configuration is located at:

```text
experiments/SIM DATA/osm.sumocfg
```

It references network, route/trip, and polygon files in the same directory. Check that the referenced route files exist and are valid for the installed SUMO version before execution.

---

## Running the Primary Simulation

The primary controller is:

```text
experiments/adaptive_traffic_realtime_5_lanejunction.py
```

Run it from the `experiments` directory so that the default relative configuration path `SIM.sumocfg` resolves as intended:

```powershell
cd experiments
python adaptive_traffic_realtime_5_lanejunction.py
```

The script's no-argument mode uses the `Args` class near the top of the file. Its supplied defaults are:

```python
class Args:
    sumo_cfg = "SIM.sumocfg"
    tl_id = "clusterJ23_J26_clusterJ18_J19_J20_cluster_11693513535_1783433672_1783433674_1783433694_#1more"
    formula = "webster"
    gui = True
    max_steps = 7200
    min_green = 10.0
    step_length = 1.0
    save_plots = None
```

These are scenario-specific values. Confirm that the traffic-light ID exists in the selected SUMO network and that the configuration file points to valid scenario assets.

### Command-line execution

When command-line arguments are supplied, the script requires both `--sumo-cfg` and `--tl-id`.

Example:

```bash
python adaptive_traffic_realtime_5_lanejunction.py \
  --sumo-cfg "SIM DATA/osm.sumocfg" \
  --tl-id "YOUR_TRAFFIC_LIGHT_ID" \
  --formula webster \
  --gui \
  --max-steps 7200 \
  --min-green 10 \
  --step-length 1
```

Windows PowerShell can use the same command on one line:

```powershell
python adaptive_traffic_realtime_5_lanejunction.py --sumo-cfg "SIM DATA/osm.sumocfg" --tl-id "YOUR_TRAFFIC_LIGHT_ID" --formula webster --gui --max-steps 7200 --min-green 10 --step-length 1
```

Replace `YOUR_TRAFFIC_LIGHT_ID` with an actual traffic-light ID from the selected network.

### Available command-line arguments

| Argument | Required | Default | Description |
|---|---|---:|---|
| `--sumo-cfg` | Yes (CLI mode) | — | Path to the SUMO configuration file |
| `--tl-id` | Yes (CLI mode) | — | SUMO traffic-light ID to control |
| `--formula` | No | `webster` | `webster` or `modified` |
| `--gui` | No | Disabled in CLI mode | Launches `sumo-gui` instead of `sumo` |
| `--max-steps` | No | `7200` | Maximum controller simulation steps |
| `--min-green` | No | `10.0` | Minimum green time in seconds |
| `--step-length` | No | `1.0` | SUMO simulation step length in seconds |
| `--save-plots` | No | `None` | Directory in which plots are saved |

### Selecting the timing formula

Webster:

```bash
python adaptive_traffic_realtime_5_lanejunction.py --sumo-cfg "path/to/scenario.sumocfg" --tl-id "YOUR_TL_ID" --formula webster
```

Modified Webster:

```bash
python adaptive_traffic_realtime_5_lanejunction.py --sumo-cfg "path/to/scenario.sumocfg" --tl-id "YOUR_TL_ID" --formula modified
```

### Saving plots

Provide an output directory through `--save-plots`:

```bash
python adaptive_traffic_realtime_5_lanejunction.py --sumo-cfg "path/to/scenario.sumocfg" --tl-id "YOUR_TL_ID" --gui --save-plots results
```

The controller saves:

```text
results/
├── performance.png
└── green_dist.png
```

---

## Running the Additional Experiment

`src/Las_Vegas.py` has a separate configuration section near the beginning of the file.

Before running it, update:

- `SUMO_CONFIG` to the absolute or valid relative path of your SUMO configuration.
- `TLS_ID` to a traffic-light ID in that network.
- `LANE_IDS` to lane IDs that exist in the selected network.

The script currently requires `SUMO_HOME` to be set and imports TraCI after adding SUMO's tools directory to `sys.path`.

Run:

```bash
python src/Las_Vegas.py
```

The script runs the deterministic simulation and then the randomized simulation, generates plots, prints numerical comparisons, and waits for input before exiting.

**Reproducibility:** The script sets NumPy's random seed to `42` in its entry point, but it also uses Python's `random` module. The Python random generator is not seeded in the supplied code, so the randomized experiment may vary between runs.

---

## Running the Notebook

From the repository root:

```bash
jupyter notebook src/CSE400_plots_data.ipynb
```

Or:

```bash
jupyter lab src/CSE400_plots_data.ipynb
```

Run the notebook cells in order. It generates plots for arrival distributions, queue-length distributions, waiting times, inequality checks, and the risk objective.

---

## Configuration Guide

### Primary controller configuration

The main timing parameters are defined in the `IntersectionConfig` dataclass in the adaptive controller file.

| Parameter | Meaning |
|---|---|
| `saturation_flow` | Assumed saturation flow in vehicles/hour |
| `lost_time_per_phase` | Lost time assigned to each signal phase |
| `min_cycle` | Lower bound for the calculated cycle |
| `max_cycle` | Upper bound for the calculated cycle |
| `min_green` | Minimum green time allocated to each phase |
| `max_green_factor` | Upper bound factor used for fuzzy extension |
| `fuzzy_trigger_remaining` | Remaining phase time below which fuzzy adjustment is evaluated |

The simulation-level arguments (`max_steps`, `step_length`, `min_green`, SUMO configuration, and traffic-light ID) are passed through `SUMORunner`.

### Traffic-light ID discovery

The configured traffic-light ID must match an ID in the SUMO network. One way to inspect traffic-light IDs is to load the network in `sumo-gui` or query it with a small TraCI script after starting the simulation:

```python
print(traci.trafficlight.getIDList())
```

Do not assume that the default ID in the script is valid for a different network.

### Detector mapping

`SUMORunner` accepts an optional detector mapping of the form:

```python
{
    1: ["detector_id_1", "detector_id_2"],
    2: ["detector_id_3"]
}
```

The mapping associates controller phase IDs with induction-loop detector IDs. The supplied `main()` does not pass a detector map, so the default lane-based passing-rate estimate is used.

---

## Output and Visualizations

### Primary adaptive controller

| Output | Description |
|---|---|
| Terminal log | Startup information, detected phases, cycle timing, and final averages |
| `performance.png` | Cycle length, waiting time, travel-time estimate, and average speed by cycle |
| `green_dist.png` | Heatmap of phase green-time allocation by cycle |

Plots are displayed interactively if `--save-plots` is omitted. If a save directory is provided, they are written to that directory.

### Las Vegas experiment

The additional experiment creates several plots, including waiting-time comparisons, queue comparisons, distribution/CDF analysis, throughput proxy, and queue-versus-wait scatter plots. It also prints average waiting-time and queue-related statistics.

### Notebook

The notebook displays the generated probability distributions and numerical inequality checks inline.

---

## Troubleshooting

### `traci not found`

Check that SUMO is installed and that Python can access its TraCI module.

```bash
python -c "import traci; print('TraCI OK')"
```

If this fails, verify `SUMO_HOME`, the SUMO `tools` directory, and the installed `traci` package.

### `SUMO_HOME not set`

Set the environment variable to the SUMO installation directory. `Las_Vegas.py` explicitly raises an error when `SUMO_HOME` is missing.

### SUMO configuration file not found

Run the primary script from the correct working directory or pass an explicit path through `--sumo-cfg`.

### Referenced network or route file is missing

Open the `.sumocfg` file and verify every path under its `input` section. SUMO resolves relative paths with respect to the configuration file's location.

In particular, the supplied `experiments/SIM.sumocfg` references a `../M3/...` directory that is not present in this archive.

### Traffic-light ID does not exist

Use the ID list from the loaded SUMO network and update `--tl-id` or the `Args.tl_id` value.

### No vehicles appear

Check that:

- The configuration references valid route or trip files.
- The route files contain trips within the simulation interval.
- The network supports the vehicle classes used by the demand files.
- The simulation time range and vehicle departure times overlap.

The primary runner performs a warm-up of up to 300 simulation steps and logs a warning if no vehicles appear.

### No cycle metrics or plots

The controller records cycle metrics only after a complete set of detected green phases has elapsed. Check the traffic-light program, phase discovery logs, simulation duration, and configured traffic-light ID.

### Fuzzy-logic warning

If `scikit-fuzzy` is not installed, the controller disables fuzzy adjustment and continues with no fuzzy extension. Install it with:

```bash
python -m pip install scikit-fuzzy
```

### SUMO GUI does not launch

Confirm that `sumo-gui` is installed and available on `PATH`. Use CLI mode without `--gui` to run the simulation without the graphical interface.

---

## Limitations and Reproducibility Notes

The following points are important when interpreting or reproducing results from the supplied code:

1. **Scenario-specific paths:** `experiments/SIM.sumocfg` refers to an external `M3` directory not included in the archive.
2. **Scenario-specific traffic-light IDs:** The primary controller's default ID must be checked against the selected network.
3. **Empty dependency file:** `requirements.txt` contains no package declarations; dependencies are documented in this README.
4. **Optional fuzzy controller:** Without `scikit-fuzzy`, fuzzy adjustments are disabled.
5. **Separate implementations:** The adaptive controller, Las Vegas experiment, and probability notebook are not wired together as a single execution pipeline.
6. **Synthetic notebook data:** The notebook explicitly describes its generated data as random and notes that accurate simulations are pending.
7. **Hard-coded Las Vegas scenario:** `Las_Vegas.py` contains an absolute Windows SUMO path and fixed lane/traffic-light IDs.
8. **Control application in Las Vegas prototype:** Its `apply_control()` currently selects phase `0`; the provided `duration` argument is not applied as a signal duration.
9. **Randomness:** The Las Vegas experiment seeds NumPy but does not seed Python's `random` module.
10. **Metric interpretation:** The primary controller's travel-time value is an elapsed-time estimate for vehicles currently observed, not necessarily completed-trip travel time.
11. **Detector use:** The primary `main()` does not supply induction-loop detector mappings; passing rate is therefore estimated from moving vehicles.
12. **No bundled benchmark conclusion:** The archive does not establish a measured percentage improvement over fixed-time or another baseline. Such claims require controlled experiments using identical demand, network, simulation duration, and random seeds.

For a fair comparison, keep the SUMO network, traffic demand, simulation horizon, vehicle definitions, and measurement methodology consistent across all compared controllers. Run multiple random seeds where stochastic demand is used, and report both central tendency and variability.

---

## Research Reference

The primary adaptive traffic-control implementation documents the following reference as its basis:

Ali et al., *IEEE Access* (2021). DOI:

[https://doi.org/10.1109/ACCESS.2021.3094270](https://doi.org/10.1109/ACCESS.2021.3094270)

The formulas and implementation details in this repository should be checked against the original publication before being treated as a strict reproduction of the paper.

---

## Contributing

Contributions and improvements can focus on:

- Replacing hard-coded paths and IDs with portable configuration.
- Adding a validated dependency file.
- Providing a common experiment runner for controller comparisons.
- Adding reproducible random-seed handling.
- Exporting cycle metrics to CSV for analysis.
- Validating detector-to-phase mappings.
- Comparing fixed-time, Webster, Modified Webster, and fuzzy-adjusted control under identical demand.
- Adding automated checks for SUMO configuration and network identifiers.

When submitting changes, include the SUMO version, Python version, scenario configuration, traffic-light ID, command used, and relevant output metrics.

---

## License

No license file was included in the supplied project archive. Unless a license is added by the repository owner, the project's reuse and redistribution terms are not explicitly specified.