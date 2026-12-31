"""Draw the figures of the paper from the finished tables: python draw.py trial|main [style] [folder]

Needs matplotlib and numpy, and the numbers that results.py has written. Every share and range comes from
../runs/<run>_numbers.csv. Only where the loop ends, the pairs of places and the map of one bug set are worked out here,
straight from the raw tables, and the first is checked against the same file.
Writes a PDF for the paper and a PNG for the slides.
"""
import csv, json, lzma, sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import LinearSegmentedColormap

from styles import STYLES

HERE = Path(__file__).resolve().parent
RUN = sys.argv[1]
S = STYLES[sys.argv[2] if len(sys.argv) > 2 else "paper"]
OUT = Path(sys.argv[3]) if len(sys.argv) > 3 else HERE / RUN
OUT.mkdir(parents=True, exist_ok=True)
SETS = 12 if RUN == "trial" else 200
SIMS, KINDS = ("racing", "rivers", "solar"), {"one": "one place", "varied": "varied data"}
WIDTH = 5.5  # inches, the text width of the paper

plt.rcParams.update({
    "font.family": S["font"], "mathtext.fontset": "custom", "font.size": 7.5, "axes.titlesize": 8, "axes.titleweight": "semibold",
    "axes.titlelocation": "left", "axes.labelsize": 7.5, "xtick.labelsize": 7, "ytick.labelsize": 7, "legend.fontsize": 7,
    "text.color": S["ink"], "axes.labelcolor": S["soft"], "xtick.color": S["soft"], "ytick.color": S["soft"],
    "axes.edgecolor": S["line"], "axes.linewidth": 0.6, "axes.spines.top": False, "axes.spines.right": False,
    "axes.spines.left": False, "axes.spines.bottom": False,
    "xtick.major.size": 0, "ytick.major.size": 0, "xtick.major.pad": 3, "ytick.major.pad": 4,
    "grid.color": S["line"], "grid.linewidth": 0.6, "axes.axisbelow": True, "legend.frameon": False,
    "figure.facecolor": "white", "savefig.facecolor": "white", "pdf.fonttype": 42, "savefig.pad_inches": 0.02,
})

numbers = {(r["simulator"], r["data"], r["number"]): [float(r[c]) for c in ("value", "low", "high")]
           for r in csv.DictReader(open(HERE.parent / f"runs/{RUN}_numbers.csv"))}
get = lambda sim, kind, name: 100 * np.array(numbers[sim, kind, name])


def tables(sim):
    """the bug sets that count, by kind of data"""
    out = {k: {} for k in KINDS}
    whole = HERE.parent / f"runs/raw/{RUN}_{sim}.jsonl.xz"
    for p in [whole] if whole.exists() else sorted((HERE.parent / "runs/raw/parts").glob(f"{RUN}_{sim}.*.jsonl.xz")):
        for l in lzma.open(p, "rt"):
            d = json.loads(l)
            if d.get("counts"):
                out[d["kind"]][d["set"]] = d
    return {k: [v[s] for s in sorted(v)[:SETS]] for k, v in out.items()}


def errors(d):
    """tuned error of the 32 versions over all 8 units, and the smallest rise that can be seen"""
    e = np.array(d["tuned"], dtype=float)[:, :32]
    return np.where(np.isfinite(e), e, np.inf).mean(0), 1e-4 * np.mean(d["mean"])


def verdict(a, b, floor, cut=0.01):
    """1 if b looks worse than a, -1 if better, 0 if there is nothing to see"""
    return int(b > a * (1 + cut) and b - a > floor) - int(b < a * (1 - cut) and a - b > floor)


def save(fig, name):
    fig.savefig(OUT / f"{name}.pdf")
    fig.savefig(OUT / f"{name}.png", dpi=300)
    plt.close(fig)


def draft(fig):
    if RUN == "trial":
        fig.text(0.995, 0.004, "trial run, 12 bug sets each, not a result", ha="right", va="bottom", fontsize=5.5, color=S["soft"])


def dot(ax, x, y, low, high, color, hollow=False, across=True, size=5.5):
    """a number with its range"""
    line = ([low, high], [y, y]) if across else ([x, x], [low, high])
    ax.plot(*line, color=color, lw=1.5, solid_capstyle="round", zorder=3)
    ax.plot([x], [y], "o", ms=size + 1.8, color="white", zorder=4)
    ax.plot([x], [y], "o", ms=size, mfc="white" if hollow else color, mec=color, mew=1.3, zorder=5)


def opening():
    """one correct fix in one river: worse straight away, still worse after tuning again, and yet the right way to go"""
    ex = json.load(open(HERE / "example.json"))
    fig, axes = plt.subplots(1, 4, figsize=(WIDTH, 1.95), sharey=True)
    fig.subplots_adjust(left=0.065, right=0.99, top=0.66, bottom=0.12, wspace=0.09)
    start = ex["errors"]["6:6"]
    steps = [("6:6", "Two bugs", "tuned to the data", S["quiet"]), ("6:4", "One bug fixed", "same settings", S["first"]),
             ("4:4", "One bug fixed", "tuned again", S["again"]), ("0:0", "Both bugs fixed", "tuned again", S["quiet"])]
    days = np.arange(len(ex["measured"]))
    for n, (ax, (pair, head, how, color)) in enumerate(zip(axes, steps)):
        ax.fill_between(days, 0, ex["measured"], color=S["fill"], lw=0)
        ax.plot(days, ex[pair], color=color if color != S["quiet"] else S["ink"], lw=0.9)
        change = 100 * (ex["errors"][pair] / start - 1)
        ax.text(0, 1.47, head, transform=ax.transAxes, fontsize=8, fontweight="semibold", va="center")
        ax.text(0, 1.3, how, transform=ax.transAxes, fontsize=7, color=S["soft"], va="center")
        ax.text(0, 1.11, f"error {ex['errors'][pair]:.2f}" + (f", {change:+.0f}%".replace("-", "\u2212") if n else ""), transform=ax.transAxes, fontsize=7.5, va="center", fontweight="semibold" if n else "normal")
        ax.set_xlim(0, len(days))
        ax.set_ylim(0, 2.7)
        ax.set_yticks([1, 2], ["1", "4"])
        ax.grid(axis="y")
        ax.set_xticks([15, 107, 197, 288], ["Oct", "Jan", "Apr", "Jul"])
    axes[0].text(330, 1.2, "simulated", ha="right", fontsize=6.5)
    axes[0].text(140, 0.12, "measured", ha="center", fontsize=6.5)
    axes[0].text(-0.03, 1.0, "mm", transform=axes[0].transAxes, fontsize=7, color=S["soft"], ha="right", va="center")
    save(fig, "opening")


def method():
    """what happens to one bug set"""
    fig = plt.figure(figsize=(WIDTH, 1.75))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set(xlim=(0, WIDTH), ylim=(0, 1.75))
    ax.axis("off")

    def box(x, y, w, h, head, *lines, color=None):
        ax.add_patch(matplotlib.patches.FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=0.05", lw=0, fc=S["none"] if not color else color))
        ink = S["ink"] if color != S["first"] and (not color or S["dark_on_again"]) else "white"
        top = y + h / 2 + 0.062 * len(lines)
        ax.text(x + w / 2, top, head, ha="center", va="center", fontsize=7.5, fontweight="semibold", color=ink)
        for n, l in enumerate(lines):
            ax.text(x + w / 2, top - 0.135 * (n + 1), l, ha="center", va="center", fontsize=6.5, color=S["soft"] if not color else ink)

    def arrow(*points):
        ax.plot(*zip(*points[:-1], points[-1]), color=S["quiet"], lw=1, solid_joinstyle="round")
        (x0, y0), (x1, y1) = points[-2:]
        ax.annotate("", (x1 + 0.02, y1), (x1 - 0.05, y1), arrowprops={"arrowstyle": "-|>,head_width=0.13,head_length=0.25", "color": S["quiet"], "lw": 1, "shrinkA": 0, "shrinkB": 0})

    h, mid = 0.62, 0.98
    box(0.05, mid - h / 2, 0.98, h, "Simulator", "correct equations")
    arrow((1.03, mid), (1.19, mid))
    box(1.21, mid - h / 2, 0.98, h, "Plant 5 bugs", "single slips", "in the code")
    arrow((2.19, mid), (2.35, mid))
    box(2.37, mid - h / 2, 1.02, h, "Tune", "settings fitted", "to 8 laps or years")
    arrow((3.39, mid), (3.46, mid), (3.46, 1.4), (3.59, 1.4))
    arrow((3.39, mid), (3.46, mid), (3.46, 0.56), (3.59, 0.56))
    box(3.61, 1.4 - 0.23, 0.84, 0.46, "Fix one bug", "same settings", color=S["first"])
    box(3.61, 0.56 - 0.23, 0.84, 0.46, "Fix one bug", "tune again", color=S["again"])
    arrow((4.45, 1.4), (4.55, 1.4))
    arrow((4.45, 0.56), (4.55, 0.56))
    ax.text(4.61, 1.4, "error up by >1%:\nlooks worse\nstraight away", fontsize=6.5, va="center", linespacing=1.35)
    ax.text(4.61, 0.56, "error up by >1%:\nlooks worse after\ntuning again", fontsize=6.5, va="center", linespacing=1.35)
    ax.text(0.05, 0.12, "All 32 mixes of the 5 bugs and all 80 single fixes between them, on measured data and on made-up data without other flaws",
            fontsize=6.5, color=S["soft"], va="center")
    save(fig, "method")


def main_result():
    """how often a correct fix looks worse, straight away and once the settings are tuned again"""
    fig, axes = plt.subplots(1, 3, figsize=(WIDTH, 2.75), sharey=True)
    fig.subplots_adjust(left=0.2, right=0.975, top=0.86, bottom=0.155, wspace=0.14)
    rows = [("straight away", "one"), ("straight away", "varied"), ("re-tuned", "one"), ("re-tuned", "varied")]
    at = [0, 1, 2.5, 3.5]
    for ax, sim in zip(axes, SIMS):
        for y, (way, kind) in zip(at, rows):
            color = S["first"] if way == "straight away" else S["again"]
            for name, up, hollow in ((f"looks worse, {way}", 0, False), (f"clean: looks worse, {way}", 0.27, True)):
                v, low, high = get(sim, kind, name)
                dot(ax, v, y + up, low, high, color if not hollow else S["quiet"], hollow, size=5.5 if not hollow else 4)
                if not hollow:
                    ax.text(v, y - 0.17, f"{v:.0f}%", ha="center", va="bottom", fontsize=7, fontweight="semibold")
        ax.set_title(sim, pad=6)
        ax.set_xlim(0, 100)
        ax.set_ylim(3.95, -0.6)
        ax.set_xticks([0, 25, 50, 75, 100], ["0", "25%", "50%", "75%", ""])
        ax.grid(axis="x")
    axes[0].set_yticks(at, [KINDS[k] for _, k in rows])
    for y, words in ((-0.5, "Straight away"), (2, "After tuning again")):
        axes[0].text(-0.07, y, words, transform=axes[0].get_yaxis_transform(), fontsize=7.5, fontweight="semibold", va="center", ha="right")
    axes[1].set_xlabel("share of correct fixes that make the match look worse")
    marks = [plt.Line2D([], [], marker="o", ms=5, color=S["ink"], lw=1.5), plt.Line2D([], [], marker="o", ms=4, mfc="white", mew=1.3, color=S["quiet"], lw=1.5)]
    fig.legend(marks, ["measured data", "made-up data where the planted bugs are the only flaws"], loc="upper right", ncols=2, bbox_to_anchor=(0.99, 1.01), handlelength=1.6, columnspacing=1.6)
    draft(fig)
    save(fig, "main_result")


def by_bugs_left():
    """after re-tuning, against the number of other bugs that are still in"""
    fig, axes = plt.subplots(2, 3, figsize=(WIDTH, 3.05), sharex=True, sharey=True)
    fig.subplots_adjust(left=0.085, right=0.985, top=0.81, bottom=0.13, wspace=0.1, hspace=0.32)
    top = max(get(s, k, f"{c}looks worse, re-tuned, {n} left")[2] for s in SIMS for k in KINDS for c in ("", "clean: ") for n in range(1, 6))
    for row, kind in zip(axes, KINDS):
        for ax, sim in zip(row, SIMS):
            for control, color in (("clean: ", S["quiet"]), ("", S["again"])):
                v = np.array([get(sim, kind, f"{control}looks worse, re-tuned, {n} left") for n in range(1, 6)])
                ax.fill_between(range(5), v[:, 1], v[:, 2], color=color, alpha=0.13, lw=0)
                ax.plot(range(5), v[:, 0], color=color, lw=1.5, solid_capstyle="round", zorder=3)
                ax.plot(range(5), v[:, 0], "o", ms=4.5, mfc="white" if control else color, mec=color, mew=1.3, zorder=4, clip_on=False)
            ax.set_title(f"{sim}, {KINDS[kind]}", pad=4)
            ax.set_ylim(0, np.ceil(top / 10) * 10)
            ax.yaxis.set_major_locator(plt.MultipleLocator(20))
            ax.yaxis.set_major_formatter(lambda x, _: f"{x:.0f}%")
            ax.set_xticks(range(5))
            ax.set_xlim(-0.2, 4.2)
            ax.grid(axis="y")
    axes[1, 1].set_xlabel("other bugs still in the simulator")
    marks = [plt.Line2D([], [], marker="o", ms=4.5, color=S["again"], lw=1.5), plt.Line2D([], [], marker="o", ms=4.5, mfc="white", mew=1.3, color=S["quiet"], lw=1.5)]
    fig.legend(marks, ["measured data", "made-up data where the planted bugs are the only flaws"], loc="upper left", ncols=2, bbox_to_anchor=(0.072, 0.955), handlelength=1.6, columnspacing=1.6)
    fig.text(0.085, 0.985, "Share of correct fixes that look worse after tuning again", fontsize=8, fontweight="semibold", va="top")
    draft(fig)
    save(fig, "by_bugs_left")


def loop_ends(d):
    """chance that the keep-if-better loop ends with 0 to 5 bugs, every fix that helps being tried first equally often"""
    e, floor = errors(d)
    chance, ends = np.zeros(32), np.zeros(6)
    chance[31] = 1
    for v in sorted(range(32), key=lambda v: -v.bit_count()):
        kept = [v ^ 1 << i for i in range(5) if v >> i & 1 and verdict(e[v], e[v ^ 1 << i], floor, 0.001) < 0]
        for w in kept:
            chance[w] += chance[v] / len(kept)
        if not kept:
            ends[v.bit_count()] += chance[v]
    return ends


def loop():
    """where a loop that keeps a fix only if the match gets better comes to a stop"""
    fig, (ax, right) = plt.subplots(1, 2, figsize=(WIDTH, 2.0), sharey=True, width_ratios=[2.1, 1])
    fig.subplots_adjust(left=0.185, right=0.965, top=0.79, bottom=0.17, wspace=0.08)
    y, ticks = 0, []
    for sim in SIMS:
        for kind in KINDS:
            ends = np.mean([loop_ends(d) for d in data[sim][kind]], axis=0)
            assert abs(ends @ np.arange(6) - numbers[sim, kind, "loop, bugs left"][0]) < 1e-5, "does not match results.py"
            left = 0
            for n, share in enumerate(100 * ends):
                ax.barh(y, share, left=left, height=0.62, color=S["steps"][n], edgecolor="white", linewidth=1.2)
                if share > 7:
                    ax.text(left + share / 2, y, f"{share:.0f}", ha="center", va="center", fontsize=6.5, color="white" if n > S["dark_from"] else S["ink"])
                left += share
            dot(right, *(lambda v: (v[0], y, v[1], v[2]))(get(sim, kind, "loop ends with a blocked fix")), S["again"])
            ticks.append((y, f"{sim}, {KINDS[kind]}"))
            y += 1
        y += 0.35
    ax.set_yticks(*zip(*ticks))
    ax.set_ylim(y - 0.8, -0.55)
    ax.set_xlim(0, 100)
    right.set_xlim(0, 100)
    ax.set_xticks([0, 25, 50, 75, 100], ["0", "25%", "50%", "75%", ""])
    right.set_xticks([0, 25, 50, 75, 100], ["0", "", "50%", "", "100%"])
    right.grid(axis="x")
    fig.text(0.185, 0.985, "Bugs left when the loop stops", fontweight="semibold", va="top", fontsize=8)
    right.set_title("Stopped by a correct fix\nthat looks worse", pad=5)
    marks = [plt.Rectangle((0, 0), 1, 1, color=c) for c in S["steps"]]
    fig.legend(marks, [str(n) for n in range(6)], loc="upper left", ncols=6, bbox_to_anchor=(0.175, 0.915), handlelength=0.9, handleheight=0.9, columnspacing=1.1, handletextpad=0.4)
    draft(fig)
    save(fig, "loop")


def pairs():
    """two bugs in, one is fixed: how often that looks worse after re-tuning, for every pair of places"""
    fig, axes = plt.subplots(1, 3, figsize=(WIDTH, 2.25))
    fig.subplots_adjust(left=0.045, right=0.99, top=0.89, bottom=0.2, wspace=0.16)
    shade = LinearSegmentedColormap.from_list("shade", S["shade"])
    for ax, sim in zip(axes, SIMS):
        codes = sorted({r["place"] for r in csv.DictReader(open(HERE.parent / "bugs/bugs.csv")) if r["simulator"] == sim})
        worse, drawn = np.zeros((2, len(codes), len(codes)))
        for kind in KINDS:
            for d in data[sim][kind]:
                e, floor = errors(d)
                at = [codes.index(b.split("-")[0]) for b in d["bugs"].split()]
                for i in range(5):
                    for j in range(5):
                        if i != j:
                            a, b = max(at[i], at[j]), min(at[i], at[j])
                            drawn[a, b] += 1
                            worse[a, b] += verdict(e[1 << i | 1 << j], e[1 << i], floor) > 0
        n = len(codes)
        share = np.where(drawn > 0, worse / np.maximum(drawn, 1), np.nan)
        for a in range(n):
            for b in range(a):
                ax.add_patch(plt.Rectangle((b - 0.45, a - 0.45), 0.9, 0.9, lw=0, color=shade(share[a, b] / 0.75) if drawn[a, b] else S["none"]))
        ax.set_xlim(-0.6, n - 1.4)
        ax.set_ylim(n - 0.4, 0.4)
        ax.set_aspect("equal")
        ax.set_xticks(range(0, n - 1), [c[1:].lstrip("0") for c in codes[:-1]], fontsize=5)
        ax.set_yticks(range(1, n), [c[1:].lstrip("0") for c in codes[1:]], fontsize=5)
        ax.set_title(sim, pad=4)
    bar = fig.add_axes([0.36, 0.085, 0.28, 0.025])
    bar.imshow(np.linspace(0, 1, 256)[None], aspect="auto", cmap=shade, extent=(0, 75, 0, 1))
    bar.set_yticks([])
    bar.set_xticks([0, 25, 50, 75], ["0", "25", "50", "75%"], fontsize=6)
    fig.text(0.35, 0.098, "fixing one of the two bugs looks worse", ha="right", va="center", fontsize=6.5, color=S["soft"])
    fig.text(0.65, 0.098, "grey: never drawn together" , ha="left", va="center", fontsize=6.5, color=S["soft"])
    draft(fig)
    save(fig, "pairs")


def one_set(sim="racing", kind="varied", which=0):
    """all 32 versions of one bug set and the 80 correct single fixes between them"""
    d = data[sim][kind][which]
    e, floor = errors(d)
    fig, ax = plt.subplots(figsize=(WIDTH * 0.65, 2.3))
    fig.subplots_adjust(left=0.13, right=0.98, top=0.9, bottom=0.19)
    y = 100 * (e / e[0] - 1)
    for v in range(32):
        for i in range(5):
            if v >> i & 1:
                w = v ^ 1 << i
                worse = verdict(e[v], e[w], floor) > 0
                ax.plot([5 - v.bit_count(), 5 - w.bit_count()], [y[v], y[w]], color=S["again"] if worse else S["line"], lw=1.4 if worse else 0.7, zorder=3 if worse else 2)
    for v in range(32):
        ax.plot(5 - v.bit_count(), y[v], "o", ms=5, color="white", zorder=4)
        ax.plot(5 - v.bit_count(), y[v], "o", ms=3.4, color=S["ink"], zorder=5)
    ax.set_xticks(range(6), [str(5 - n) for n in range(6)])
    ax.set_xlabel("planted bugs still in")
    ax.yaxis.set_major_formatter(lambda x, _: f"{x:+.0f}%" if x else "0")
    ax.set_title("Error after tuning, compared with no planted bugs", fontweight="normal", fontsize=7.5, color=S["soft"])
    ax.grid(axis="y")
    draft(fig)
    save(fig, "one_set")


if __name__ == "__main__":
    data = {sim: tables(sim) for sim in SIMS}
    for f in (opening, method, main_result, by_bugs_left, loop, pairs, one_set):
        f()
    print("figures in", OUT)
