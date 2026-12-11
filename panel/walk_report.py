"""Compare walks from the recordings: which way each one drifted, how fast, and what steered it.

Every walk the panel records keeps the board's own @step lines in its .json ("steps"): the heading
after each step, summed on the board from the gyro, the two-step mean it steers on (the pair, or
stride), and the steer that step walked with. This reads them, groups the walks that had the same
settings and steering, and says:

  drift     degrees a step, + left: a straight line through the pair heading from step 2 on (step 1
            is mostly the first lean). Over 15 steps 0.3 a step is 4.5 degrees.
  steering  degrees a step one unit of steer changes the drift, fitted over every step of a gait
            (- turns right, as meant). Only when the steer varied between walks: a hold that always
            sits at full steer can't tell its effect from the drift's.
  flags     steering pinned at full the whole walk (no reserve left), the rock's ankles at their 18
            degree stop (more Tilt can't change anything then), a fall.

    py -3.13 walk_report.py                  the newest day's walks, a table and a chart
    py -3.13 walk_report.py --day 20261207   another day
    py -3.13 walk_report.py --last 12        the last 12 walks, whatever day
    py -3.13 walk_report.py --all
    py -3.13 walk_report.py --plan edc18d472b05   one walk plan's walks (its sig)

The panel's Walk page runs the same thing (Compare today's walks, or this plan's at a plan's end) and uses
summary() after every walk.
"""
import argparse
import glob
import json
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REC_DIR = os.path.join(HERE, "recordings")
ANKLE_STOP = 18.0         # walk.cpp ANKLE_MAX: the rock's ankles can't go further in
PINNED = 0.99             # |steer| this big is full steer


# ---- one walk
def pairs(steps):
    """The two-step heading after each step; older boards didn't send it, so it is rebuilt the same way."""
    out, last = [], 0.0
    for s in steps:
        if s.get("stride") is not None:
            out.append(float(s["stride"]))
        else:
            out.append((float(s["heading"]) + last) / 2)
        last = float(s["heading"])
    return out


def steering_of(walk, steps):
    """How this walk was steered, as a short label."""
    f = walk.get("fixed")
    if f:
        return f"fixed {f['steer']:+.2f} {f.get('lever', 'both')}"
    if "heading" in walk and not walk["heading"]:
        return "hold off"
    if "heading" not in walk:
        return "hold ?"
    sign = steps[-1].get("sign", 1) if steps else 1
    lever = lever_of(walk, steps)
    extra = ([lever] if lever != "both" else []) + (["sign -1"] if sign < 0 else [])
    return "hold on" + (f" ({', '.join(extra)})" if extra else "")


def lever_of(walk, steps=()):
    """The lever a walk steered through: a fixed steer's own, else the one its @step lines name (the rock's
    hold steers with time since 2026-12-09); older boards didn't say, and their hold used both."""
    f = walk.get("fixed")
    if f:
        return f.get("lever", "both")
    return (steps[-1].get("lever") if steps else None) or "both"


def settings_of(walk):
    if walk.get("gait") == "rock":
        return (f"swing {walk.get('rswing', 30):g}, tilt {walk.get('tilt', 9):g}, {walk.get('freq', 1.3):g}/s, "
                f"lift {walk.get('lift', 0):g}")
    return f"lean {walk.get('lean', 12):g}, swing {walk.get('swing', 20):g}, hold {walk.get('hold', 150)}"


def analyse(steps, walk=None):
    """Numbers and flags for one walk's @step lines (the panel's step_log has the same keys)."""
    walk = walk or {}
    n = len(steps)
    if n == 0:
        return None
    pr = pairs(steps)
    steer = np.array([float(s.get("steer", 0)) for s in steps])
    ankle = np.array([float(s.get("ankle", 0)) for s in steps])
    k = np.arange(1, n + 1)
    slope = float(np.polyfit(k[1:], pr[1:], 1)[0]) if n >= 4 else None
    rock = walk.get("gait") == "rock"
    held = walk.get("heading", True) and not walk.get("fixed")
    return {
        "n": n, "end": pr[-1], "slope": slope, "pairs": pr,
        "steer_mean": float(steer[1:].mean()) if n > 1 else float(steer[0]),
        "pinned": bool(held and n >= 4 and np.mean(np.abs(steer[1:]) >= PINNED) >= 0.8),
        "pinned_side": "right" if steer[1:].mean() > 0 else "left",
        "ankle_stop": bool(rock and n >= 4 and ankle[1:].mean() >= ANKLE_STOP - 0.5),
        "lean": float(np.mean([abs(float(s.get("lean", 0))) for s in steps])),
    }


def summary(steps, walk=None):
    """One line after a walk, and the hints that go with it (the panel shows both)."""
    a = analyse(steps, walk)
    if not a:
        return "", []
    side = "left" if a["end"] > 0 else "right"
    text = f"Ended {abs(a['end']):.1f}° {side} after {a['n']} steps"
    if a["slope"] is not None:
        text += f" ({a['slope']:+.2f}° a step, + left)"
    hints = []
    if a["pinned"]:
        hints.append(f"Steering sat at full {a['pinned_side']} the whole walk: it held as hard as it can, with "
                     "nothing in reserve.")
    if a["ankle_stop"]:
        hints.append(f"The ankles were at their {ANKLE_STOP:g}° stop and the body only reached {a['lean']:.0f}° of "
                     "roll: a bigger Tilt can't change this rock.")
    return text + ".", hints


# ---- many walks
def nice(day):
    return f"{day[:4]}-{day[4:6]}-{day[6:8]}"


def load(rec_dir=REC_DIR, day=None, last=None, everything=False, plan=None):
    """The walks to compare: the newest day's, or one day's, the last N, every one, or one walk plan's (its sig,
    the "plan" in each plan walk's recording: a plan can test new firmware, so the day's other walks stay out)."""
    files = sorted(glob.glob(os.path.join(rec_dir, "rec_*.json")))
    runs = []
    for f in files:
        try:
            with open(f, encoding="utf-8") as fh:
                d = json.load(fh)
        except (OSError, ValueError):
            continue
        steps, walk = d.get("steps") or [], d.get("walk") or {}
        if len(steps) < 4 or not walk:
            continue
        if plan and (d.get("plan") or {}).get("sig") != plan:
            continue
        name = os.path.basename(f)[4:-5]          # 20261208_221305
        runs.append({"name": name, "day": name[:8], "walk": walk, "steps": steps, "ended": d.get("ended", "?"),
                     "gait": walk.get("gait", "shuffle"), "settings": settings_of(walk),
                     "steering": steering_of(walk, steps), "lever": lever_of(walk, steps), "a": analyse(steps, walk),
                     "note": " ".join(str(walk.get("note") or "").split())})   # the panel's note: what was different
    if last:
        return runs[-last:]
    if everything or plan or not runs:
        return runs
    day = day or runs[-1]["day"]
    return [r for r in runs if r["day"] == day]


def groups(runs):
    """Walks with the same gait, settings, steering and note go together: a note ("on carpet", "new feet")
    is something that was different, so it splits a group."""
    out = {}
    for r in runs:
        out.setdefault((r["gait"], r["settings"], r["steering"], r.get("note", "")), []).append(r)
    return out


def steer_fit(runs, gait, lever="both"):
    """Degrees a step one unit of steer changes the drift, over every step of these walks: (base, per steer,
    its standard error, steps, closed), or None when the steer hardly varied. It fits the open-loop walks when
    there are any for this lever: its fixed steers, with the walks with the hold off as steer 0. A hold steers
    harder the more the robot drifts, so its walks muddle the fit (2026-12-09: the rock's time lever, +4.1 a
    unit from its fixed and off walks, came out +0.8 +-0.45 with the hold's walks in); only when there are no
    fixed walks does it fall back to every walk, and then closed is True."""
    def fit(use):
        x, y = [], []
        for r in runs:
            if r["gait"] != gait or not use(r):
                continue
            pr = r["a"]["pairs"]
            for i in range(1, len(pr)):
                x.append(float(r["steps"][i].get("steer", 0)))
                y.append(pr[i] - pr[i - 1])
        x, y = np.array(x), np.array(y)
        if len(x) < 30 or x.std() < 0.1:
            return None
        A = np.vstack([np.ones_like(x), x]).T
        c = np.linalg.lstsq(A, y, rcond=None)[0]
        res = y - A @ c
        se = float(np.sqrt((res ** 2).sum() / (len(x) - 2) / ((x - x.mean()) ** 2).sum()))
        return float(c[0]), float(c[1]), se, len(x)
    if any(r["gait"] == gait and r["walk"].get("fixed") and r["lever"] == lever for r in runs):
        f = fit(lambda r: (r["walk"].get("fixed") and r["lever"] == lever) or r["steering"] == "hold off")
        if f:
            return (*f, False)
    f = fit(lambda r: r["lever"] == lever)
    return (*f, any(r["gait"] == gait and r["lever"] == lever and r["steering"].startswith("hold on") for r in runs)) \
        if f else None


def report(runs):
    if not runs:
        return "No walks with the board's step lines in the recordings."
    days = sorted({r["day"] for r in runs})
    lines = [f"{len(runs)} walks, {nice(days[0])}" + (f" to {nice(days[-1])}" if len(days) > 1 else "")
             + ". Drift in degrees a step (+ left), end = the pair heading after the last step.", ""]
    def order(kv):   # shuffle first, then by the numbers in the settings (tilt 9 before tilt 11)
        gait, settings, steering, note = kv[0]
        return gait != "shuffle", [float(x) for x in re.findall(r"\d+(?:\.\d+)?", settings)], steering, note
    for (gait, settings, steering, note), rs in sorted(groups(runs).items(), key=order):
        sl = [r["a"]["slope"] for r in rs if r["a"]["slope"] is not None]
        ends = ", ".join(f"{r['a']['end']:+.1f}" for r in rs)
        flags = []
        if sum(r["a"]["pinned"] for r in rs) * 2 > len(rs):
            flags.append("steering pinned at full")
        if sum(r["a"]["ankle_stop"] for r in rs) * 2 > len(rs):
            flags.append("ankles at their stop")
        fell = sum(r["ended"] == "fell" for r in rs)
        if fell:
            flags.append(f"{fell} fell")
        lines.append(f"{gait:7s} {settings:34s} {steering:24s} {len(rs):2d} walk{'s' if len(rs) > 1 else ' '}  "
                     f"drift {np.mean(sl):+5.2f} (sd {np.std(sl):4.2f})  ends {ends}"
                     + (f"   [{'; '.join(flags)}]" if flags else "") + (f'   "{short(note, 40)}"' if note else ""))
    lines.append("")
    for gait in ("shuffle", "rock"):
        for lever in ("both", "ankles", "hips", "time"):
            f = steer_fit(runs, gait, lever)
            if f:
                base, k, se, n, closed = f
                verdict = ("turns it right, as meant" if k < -2 * se else "turns it LEFT, the other way from meant"
                           if k > 2 * se else "no clear effect")
                lines.append(f"steering, {gait} ({'both levers' if lever == 'both' else 'time on each foot' if lever == 'time' else lever + ' only'}), "
                             f"{n} steps{', open loop' if not closed else ''}: {base:+.2f} {k:+.2f} x steer degrees a step "
                             f"(+-{se:.2f}): {verdict}" + ("  (from hold walks: the hold steers harder the more it "
                                                         "drifts, so read it with care)" if closed else ""))
            for settings, off, n_off, levels in steer_levels(runs, gait, lever):
                pts = sorted([(0.0, 0.0)] + [(s, m - off) for s, m, _ in levels])
                d = np.diff([v for _, v in pts])
                bent = any(a * b < 0 and min(abs(a), abs(b)) > 0.5 for a, b in zip(d, d[1:]))
                lines.append(f"  {lever} against hold off ({off:+.2f} a step, {n_off} walk{'s' if n_off > 1 else ''}), "
                             "degrees a step it adds: " + ", ".join(f"{s:+g}: {m - off:+.2f} ({k})" for s, m, k in levels)
                             + ("   NOT a straight line: read these, not the fit" if bent else ""))
    return "\n".join(lines)


def steer_levels(runs, gait, lever):
    """Each fixed steer of this lever against the walks with the hold off at the same settings: a lever can bend
    (2026-12-10: the rock's time lever at +0.5 turned it 1 degree a step left, at +1 not at all), which a straight
    fit misses. [(settings, hold-off drift, its walks, [(steer, drift, walks)])]."""
    out = {}
    for r in runs:
        if r["gait"] == gait and r["a"]["slope"] is not None:
            out.setdefault(r["settings"], []).append(r)
    res = []
    for settings, rs in out.items():
        off = [r["a"]["slope"] for r in rs if r["steering"] == "hold off"]
        fixed = {}
        for r in rs:
            if r["walk"].get("fixed") and r["lever"] == lever:
                fixed.setdefault(float(r["walk"]["fixed"].get("steer", 0)), []).append(r["a"]["slope"])
        if off and fixed:
            res.append((settings, float(np.mean(off)), len(off),
                        [(s, float(np.mean(v)), len(v)) for s, v in sorted(fixed.items())]))
    return res


def short(note, n=26):
    """A note cut to fit a table column or a legend line: the whole note is in the recording."""
    return note if len(note) <= n else note[:n - 1].rstrip() + "…"


def chart(runs, out, dpi=120):
    """One panel per gait, the pair heading after each step, a colour per settings-and-steering group."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    COLORS = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2"]
    OTHER, TEXT, TEXT2, GRID = "#c4c4c4", "#191919", "#666666", "#e6e6e6"
    gaits = [g for g in ("shuffle", "rock") if any(r["gait"] == g for r in runs)]
    if not gaits:
        return None
    plt.rcParams.update({"font.family": "Segoe UI", "font.size": 9})
    rows = max(min(sum(1 for k in groups(runs) if k[0] == g), len(COLORS) + 1) for g in gaits)
    legend_h = 0.2 * rows + 0.3                  # the legends go under the plots: room for the longest
    fig, axes = plt.subplots(1, len(gaits), figsize=(6.2 * len(gaits), 4.4 + legend_h), dpi=dpi, sharey=True,
                             squeeze=False)
    for ax, gait in zip(axes[0], gaits):
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)
        for s in ("left", "bottom"):
            ax.spines[s].set_color("#bdbdbd")
        ax.tick_params(colors=TEXT2)
        ax.grid(axis="y", color=GRID, linewidth=0.8)
        ax.axhline(0, color="#9c9c9c", linewidth=1)
        gs = [(k, v) for k, v in groups(runs).items() if k[0] == gait]
        gs.sort(key=lambda kv: -len(kv[1]))      # the biggest groups get the colours
        handles, top = [], 1
        for i, ((_, settings, steering, note), rs) in enumerate(gs):
            c = COLORS[i] if i < len(COLORS) else OTHER
            for r in rs:
                y = r["a"]["pairs"]
                top = max(top, len(y))
                ax.plot(range(1, len(y) + 1), y, color=c, linewidth=1.8 if c != OTHER else 1.2, marker="o",
                        markersize=3.5, markeredgecolor="white", markeredgewidth=0.6, zorder=3 if c != OTHER else 1)
            if i < len(COLORS):
                handles.append(Line2D([], [], color=c, lw=2, marker="o", label=f"{steering}, {settings}" + (f', "{short(note)}"' if note else "")
                                      + f" ({len(rs)})"))
        if len(gs) > len(COLORS):
            handles.append(Line2D([], [], color=OTHER, lw=1.2, label=f"{len(gs) - len(COLORS)} other setting"
                                  + ("s" if len(gs) - len(COLORS) > 1 else "")))
        ax.set_xlim(0.5, top + 0.5)
        ax.set_xlabel("step", color=TEXT2)
        ax.set_title(gait.capitalize(), loc="left", color=TEXT, fontsize=11, fontweight="bold")
        ax.legend(handles=handles, loc="upper left", bbox_to_anchor=(0, -0.13), frameon=False, labelcolor=TEXT,
                  fontsize=8)
    axes[0][0].set_ylabel("heading, degrees (+ is left)", color=TEXT2)
    days = sorted({r["day"] for r in runs})
    fig.suptitle(f"{len(runs)} walks, {nice(days[0])}" + (f" to {nice(days[-1])}" if len(days) > 1 else "")
                 + ": the board's two-step heading after each step", x=0.06, ha="left", color=TEXT, fontsize=11.5,
                 fontweight="bold")
    h = 4.4 + legend_h
    fig.subplots_adjust(left=0.07, right=0.98, top=1 - 0.8 / h, bottom=(legend_h + 0.45) / h, wspace=0.12)
    fig.savefig(out, facecolor="white")
    plt.close(fig)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--rec", default=REC_DIR, help="the recordings folder")
    ap.add_argument("--day", help="YYYYMMDD (default: the newest walk's day)")
    ap.add_argument("--last", type=int, help="the last N walks, whatever day")
    ap.add_argument("--all", action="store_true", help="every walk with step lines")
    ap.add_argument("--plan", help="one walk plan's walks: its sig (suite_state.json \"plan\", or a recording's)")
    ap.add_argument("--png", help="where the chart goes (default recordings/walk_report_<day>.png)")
    args = ap.parse_args()
    runs = load(args.rec, args.day, args.last, args.all, args.plan)
    print(report(runs))
    if runs:
        out = args.png or os.path.join(args.rec, f"walk_report_{runs[-1]['day']}{'_' + args.plan if args.plan else ''}.png")
        chart(runs, out)
        print(f"\nchart: {out}")


if __name__ == "__main__":
    sys.exit(main())
