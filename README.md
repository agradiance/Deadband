# Motor deadband characterisation

Code and data for my SEMTM0043/42 Assessment 1 report, *Motor deadband: per-wheel start
thresholds across surfaces*. The report measures the PWM at which each wheel of the 3Pi+
robot starts from rest, for each wheel and direction, on six surfaces.

## Contents

| Path | What it is |
|---|---|
| `DEADBAND/` | Arduino firmware for the robot. `Controller.cpp` / `Controller.h` run the 17-test deadband experiment (button-driven, results streamed over WiFi). |
| `data/<surface>/session_*.csv` | Raw measurements, one session per surface: `smooth`, `tile`, `desk`, `rug`, `paper-1`, `paper-2`. |
| `deadband_surfaces.ipynb` | Analysis used in the report: start thresholds (PWM50, logistic fit, 95 % bootstrap interval) and running lines for every surface. Writes `results/`. |
| `make_individual_figs.py` | Builds the report's Figure 1 and Figure 2 from the data and `results/`. Writes `figures/`. |
| `deadband_analysis.ipynb` | One session in detail (set `SURFACE` in the first code cell): fraction of trials moving at each PWM with the logistic fit for every test, and the repeat and left/right comparisons. Runs in Colab the same way. |
| `dashboard/` | FastHTML dashboard for running the experiment and logging data over WiFi. |
| `DigitalTwin/` | Processing simulation (not needed for the report). |

## Data format

Rows starting `deadband,` hold one sample:
`test,case,config,stage,pwm,trial,sample,t_ms,left_cmd,right_cmd,left_count,right_count`.
Each trial is a PWM step from rest, 100 samples at 10 ms. Analysis uses rows up to the line
`# deadband experiment complete`.

## Reproduce the results

### In Google Colab (no Google Drive needed)

1. Open `deadband_surfaces.ipynb` in Colab (**File → Upload notebook**).
2. Open the **Files** panel (folder icon on the left) and drag in the data: the `data`
   folder, the six `session_*.csv` files, or this repository's zip (**Code → Download ZIP**).
3. **Runtime → Run all.** The notebook finds the session files wherever they were dropped,
   writes the results table, analysis figures and both report figures to `results/`, and
   downloads them.

### Locally

From the repository root:

```bash
pip install -r requirements.txt
jupyter nbconvert --to notebook --execute deadband_surfaces.ipynb   # or open it in Jupyter
python make_individual_figs.py    # optional: report figures into figures/
```
