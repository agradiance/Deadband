"""
Deadband analysis for the dashboard.

Works on the rows the robot sends:
  tag,test,case,config,stage,pwm,trial,sample,t_ms,left_cmd,right_cmd,left_count,right_count

The rules match the firmware's on-board rule, so the dashboard and the robot agree:
  * a trial has N samples (100 at 10 ms); the "late" half runs from sample N/2 to N
  * a driven wheel is MOVING in a trial if it advanced >= MOVE_COUNTS counts in the late half
The raw rows are always kept, so the final analysis for the report can use other rules.
"""

from dataclasses import dataclass, field

MOVE_COUNTS = 3

CONFIG_NAMES = {
    1: "left fwd", 2: "left rev", 3: "right fwd", 4: "right rev",
    5: "both fwd", 6: "both rev", 7: "spin L fwd R rev", 8: "spin L rev R fwd",
}
CASE_NAMES = {0: "upside down", 1: "on the ground"}
WHEELS = ("left", "right")

COLUMNS = ["tag", "test", "case", "config", "stage", "pwm", "trial", "sample",
           "t_ms", "left_cmd", "right_cmd", "left_count", "right_count"]


@dataclass
class Row:
    test: int
    case: int
    config: int
    stage: int
    pwm: int
    trial: int
    sample: int
    t_ms: int
    left_cmd: int
    right_cmd: int
    left_count: int
    right_count: int

    @property
    def trial_key(self):
        return (self.test, self.config, self.stage, self.pwm, self.trial)


def parse_row(line: str):
    """Returns a Row for a 'deadband,...' data line, else None."""
    parts = line.strip().split(",")
    if len(parts) != len(COLUMNS) or parts[0] != "deadband":
        return None
    try:
        return Row(*[int(p) for p in parts[1:]])
    except ValueError:
        return None


@dataclass
class TrialSummary:
    test: int
    case: int
    config: int
    stage: int
    pwm: int
    trial: int
    n_samples: int
    complete: bool
    # per wheel (index 0 = left, 1 = right)
    driven: tuple
    late_counts: tuple        # absolute counts in the late half
    late_speed: tuple         # absolute counts/s in the late half
    moving: tuple             # bool per wheel (False for an undriven wheel)


def summarise_trial(rows, complete: bool) -> TrialSummary:
    """rows: list of Row for one trial, in arrival order."""
    first = rows[0]
    n = max(r.sample for r in rows)
    mid_sample = n // 2
    mid = next((r for r in rows if r.sample == mid_sample), rows[len(rows) // 2])
    last = rows[-1]
    dt = max((last.t_ms - mid.t_ms) / 1000.0, 1e-6)
    dl = abs(last.left_count - mid.left_count)
    dr = abs(last.right_count - mid.right_count)
    driven = (first.left_cmd != 0, first.right_cmd != 0)
    moving = (driven[0] and dl >= MOVE_COUNTS, driven[1] and dr >= MOVE_COUNTS)
    return TrialSummary(first.test, first.case, first.config, first.stage, first.pwm,
                        first.trial, n, complete, driven, (dl, dr),
                        (dl / dt, dr / dt), moving)


@dataclass
class WheelResult:
    test: int
    case: int
    config: int
    wheel: str
    per_pwm: dict = field(default_factory=dict)   # pwm -> (n_moving, n_trials, mean_late_speed)
    last_none: int | None = None      # highest PWM below the onset where no trial moved
    first_all: int | None = None      # lowest PWM from which every trial at every higher PWM moved
    threshold_50: float | None = None # PWM where ~50 % of trials move (linear interpolation)
    n_trials: int = 0
    slope: float | None = None        # counts/s per PWM, fitted above the onset
    intercept: float | None = None
    zero_speed_pwm: float | None = None  # where the fitted line reaches zero speed

    @property
    def config_name(self):
        return CONFIG_NAMES.get(self.config, str(self.config))

    @property
    def case_name(self):
        return CASE_NAMES.get(self.case, str(self.case))


def wheel_results(summaries) -> list:
    """Groups complete trial summaries into one WheelResult per (test, config, driven wheel)."""
    groups = {}
    for s in summaries:
        if not s.complete:
            continue
        for w in (0, 1):
            if not s.driven[w]:
                continue
            key = (s.test, s.config, w)
            g = groups.setdefault(key, {"case": s.case, "pwm": {}})
            g["pwm"].setdefault(s.pwm, []).append(s)

    results = []
    for (test, config, w), g in sorted(groups.items()):
        res = WheelResult(test, g["case"], config, WHEELS[w])
        for pwm in sorted(g["pwm"]):
            trials = g["pwm"][pwm]
            n_mov = sum(1 for t in trials if t.moving[w])
            speed = sum(t.late_speed[w] for t in trials) / len(trials)
            res.per_pwm[pwm] = (n_mov, len(trials), speed)
            res.n_trials += len(trials)
        _bracket(res)
        _fit(res, g["pwm"], w)
        results.append(res)
    return results


def _bracket(res: WheelResult):
    pwms = sorted(res.per_pwm)
    frac = {p: res.per_pwm[p][0] / res.per_pwm[p][1] for p in pwms}
    # first_all: lowest PWM from which every tested PWM moved in every trial
    res.first_all = None
    for i, p in enumerate(pwms):
        if all(frac[q] == 1.0 for q in pwms[i:]):
            res.first_all = p
            break
    upper = res.first_all if res.first_all is not None else (pwms[-1] + 1 if pwms else 0)
    none = [p for p in pwms if p < upper and frac[p] == 0.0]
    res.last_none = max(none) if none else None
    # 50 % point
    res.threshold_50 = None
    prev = None
    for p in pwms:
        if p > upper:
            break
        if frac[p] >= 0.5:
            if prev is None or frac[prev] >= 0.5:
                res.threshold_50 = float(p)
            else:
                f0, f1 = frac[prev], frac[p]
                res.threshold_50 = prev + (0.5 - f0) * (p - prev) / (f1 - f0)
            break
        prev = p


def _fit(res: WheelResult, by_pwm, w):
    """Least-squares line of late speed vs PWM, using PWMs where every trial moved."""
    pts = []
    for pwm, trials in by_pwm.items():
        if res.first_all is not None and pwm >= res.first_all and all(t.moving[w] for t in trials):
            for t in trials:
                pts.append((pwm, t.late_speed[w]))
    if len({p for p, _ in pts}) < 3:
        return
    n = len(pts)
    mx = sum(p for p, _ in pts) / n
    my = sum(v for _, v in pts) / n
    sxx = sum((p - mx) ** 2 for p, _ in pts)
    if sxx == 0:
        return
    res.slope = sum((p - mx) * (v - my) for p, v in pts) / sxx
    res.intercept = my - res.slope * mx
    if res.slope:
        res.zero_speed_pwm = -res.intercept / res.slope


SUMMARY_COLUMNS = ["test", "case", "case_name", "config", "config_name", "wheel",
                   "n_trials", "last_none_pwm", "first_all_moving_pwm", "threshold_50_pwm",
                   "slope_cps_per_pwm", "intercept_cps", "zero_speed_pwm", "per_pwm"]


def summary_csv(results) -> str:
    def f(x, nd=2):
        return "" if x is None else (f"{x:.{nd}f}" if isinstance(x, float) else str(x))
    lines = [",".join(SUMMARY_COLUMNS)]
    for r in results:
        per = " ".join(f"{p}:{m}/{n}" for p, (m, n, _) in sorted(r.per_pwm.items()))
        lines.append(",".join([
            str(r.test), str(r.case), r.case_name, str(r.config), r.config_name, r.wheel,
            str(r.n_trials), f(r.last_none), f(r.first_all), f(r.threshold_50),
            f(r.slope), f(r.intercept), f(r.zero_speed_pwm), f'"{per}"',
        ]))
    return "\n".join(lines) + "\n"
