"""The pictures of the slides, with labels that can be read from the back of a room: python slides.py trial|main|start [folder]

They are as wide as the text of a slide and go in at that size, so a font size in here is the one on the slide.
The numbers come from the same files as in draw.py, and mean the same.
"""
import json

import matplotlib.legend_handler

from common import KINDS, SIMS, loop_ends, tables
from draw import HERE, RUN, S, draft, get, matplotlib, np, numbers, plt, save

WIDTH = 5.59  # inches
BIG, MID, SMALL = 12, 10, 9
plt.rcParams.update({"font.size": MID, "axes.titlesize": BIG, "axes.labelsize": MID, "xtick.labelsize": SMALL + 0.5, "ytick.labelsize": MID, "legend.fontsize": MID})
pale = lambda color, share=0.62: tuple(share + (1 - share) * np.array(matplotlib.colors.to_rgb(color)))
example = json.load(open(HERE / "example.json"))


def opening():
    """one correct fix in one river: worse with the same settings, still worse when tuned again, and yet the right way to go"""
    fig, axes = plt.subplots(1, 4, figsize=(WIDTH, 2.12), sharey=True)
    fig.subplots_adjust(left=0.045, right=0.998, top=0.62, bottom=0.1, wspace=0.08)
    start = example["errors"]["6:6"]
    steps = [("6:6", "Two bugs", "tuned", S["quiet"]), ("6:4", "One bug fixed", "same settings", S["first"]),
             ("4:4", "One bug fixed", "tuned again", S["again"]), ("0:0", "Both bugs fixed", "tuned again", S["quiet"])]
    days = np.arange(len(example["measured"]))
    for n, (ax, (pair, head, how, color)) in enumerate(zip(axes, steps)):
        ax.fill_between(days, 0, example["measured"], color=S["fill"], lw=0)
        ax.plot(days, example[pair], color=color if color != S["quiet"] else S["ink"], lw=1.2)
        change = 100 * (example["errors"][pair] / start - 1)
        ax.text(0, 1.52, head, transform=ax.transAxes, fontsize=10.5, fontweight="semibold", va="center")
        ax.text(0, 1.345, how, transform=ax.transAxes, fontsize=MID, color=S["soft"], va="center")
        ax.text(0, 1.12, f"error {change:+.0f}%".replace("-", "\u2212") if n else f"error {start:.2f}", transform=ax.transAxes, fontsize=BIG,
                va="center", fontweight="semibold" if n else "normal")
        ax.set_xlim(0, len(days))
        ax.set_ylim(0, 2.7)
        ax.set_yticks([1, 2], ["1", "4"], fontsize=SMALL)
        ax.grid(axis="y")
        ax.set_xticks([15, 107, 197, 288], ["Oct", "Jan", "Apr", "Jul"], fontsize=SMALL)
    axes[0].text(352, 1.1, "simulated", ha="right", fontsize=8.5)
    axes[0].text(141, 0.14, "measured", ha="center", fontsize=8.5)
    save(fig, "slide_opening")


def hidden():
    """why that fix looks worse: how much water can evaporate with both bugs, with one of them fixed, and with none"""
    water = example["evaporation"]
    right, both, one = water["no bug"], water["both"], water["tilt fixed"]
    fig = plt.figure(figsize=(WIDTH, 1.9))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set(xlim=(0, WIDTH), ylim=(-8, right * 1.31))
    ax.axis("off")
    for x, head, value, color in ((0, "Both bugs in", both, S["fill"]), (2.12, "One bug fixed", one, S["again"]), (4.24, "Both bugs fixed", right, S["fill"])):
        ax.add_patch(plt.Rectangle((x, 0), 0.68, value, lw=0, color=color))
        ax.text(x, right * 1.24, head, fontsize=11.5, fontweight="semibold", va="center")
        ax.text(x + 0.34, value + 25 if value < right else value - 45, f"{value}", ha="center", va="bottom" if value < right else "top", fontsize=13, fontweight="semibold")
    ax.plot([0, WIDTH], [right, right], color=S["ink"], lw=1, ls=(0, (4, 3)), zorder=3)
    ax.text(0, right * 1.07, f"correct: {right} mm of water can evaporate in a year", fontsize=MID, color=S["soft"], va="center")

    def push(x, a, b, words, at):
        ax.annotate("", (x, b), (x, a), arrowprops={"arrowstyle": "-|>,head_width=0.28,head_length=0.55", "color": S["ink"], "lw": 1.8, "shrinkA": 0, "shrinkB": 0})
        ax.text(x + 0.1, at, words, fontsize=MID, va="center", linespacing=1.25)

    push(0.88, right, one, "part of the\nsunlight is\nmissing", 800)
    push(1.03, one, both, "the Earth\u2019s tilt\nis doubled", 300)
    push(3.0, right, one, "part of the\nsunlight is\nstill missing", 800)
    save(fig, "slide_hidden")


def worse(way):
    """the lowest and the highest share of the six cases, in whole percent"""
    shares = [round(float(get(s, k, f"looks worse, {way}")[0])) for s in SIMS for k in KINDS]
    return min(shares), max(shares)


def square(ax, x, y, size, n, low, high, color):
    """one of 100 correct fixes: full colour up to the lowest of the six cases, pale up to the highest"""
    c = color if n < low else pale(color) if n < high else S["none"]
    ax.add_patch(matplotlib.patches.FancyBboxPatch((x, y), size, size, boxstyle=f"round,pad=0,rounding_size={0.19 * size}", lw=0, fc=c))


def title():
    """100 correct fixes in a strip, and how many of them look worse when tuned again"""
    step, size = WIDTH / 49.8, 0.09
    fig = plt.figure(figsize=(WIDTH, 0.24))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set(xlim=(0, WIDTH), ylim=(0, 0.24))
    ax.axis("off")
    for n in range(100):
        square(ax, n // 2 * step, 0.13 - n % 2 * step, size, n, *worse("re-tuned"), S["again"])
    save(fig, "slide_title")


def answer():
    """of 100 correct fixes, how many look worse"""
    wide, tall, step = 3.1, 2.02, 0.139
    fig = plt.figure(figsize=(wide, tall))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set(xlim=(0, wide), ylim=(0, tall))
    ax.axis("off")
    for x0, way, words, color in ((0, "straight away", "same settings", S["first"]), (1.68, "re-tuned", "tuned again", S["again"])):
        low, high = worse(way)
        ax.text(x0, 1.86, f"{low} to {high}", fontsize=20, fontweight="semibold", va="center")
        ax.text(x0, 1.585, words, fontsize=11, va="center", color=S["soft"])
        for n in range(100):
            square(ax, x0 + n % 10 * step, 1.29 - n // 10 * step, 0.112, n, low, high, color)
    save(fig, "slide_answer")


def method():
    """what happens to one bug set"""
    fig = plt.figure(figsize=(WIDTH, 1.56))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set(xlim=(0, WIDTH), ylim=(0, 1.6))
    ax.axis("off")

    def box(x, y, w, h, head, *lines, color=None):
        ax.add_patch(matplotlib.patches.FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=0.06", lw=0, fc=color or S["none"]))
        ink = "white" if color == S["first"] else S["ink"]
        top = y + h / 2 + 0.088 * len(lines)
        ax.text(x + w / 2, top, head, ha="center", va="center", fontsize=11, fontweight="semibold", color=ink)
        for n, l in enumerate(lines):
            ax.text(x + w / 2, top - 0.185 * (n + 1), l, ha="center", va="center", fontsize=9.5, color=S["soft"] if not color else ink)

    def arrow(*points):
        ax.plot(*zip(*points), color=S["quiet"], lw=1.4, solid_joinstyle="round")
        x, y = points[-1]
        ax.annotate("", (x + 0.03, y), (x - 0.07, y), arrowprops={"arrowstyle": "-|>,head_width=0.18,head_length=0.34", "color": S["quiet"], "lw": 1.4, "shrinkA": 0, "shrinkB": 0})

    h, mid, up, down = 0.86, 0.8, 1.27, 0.33
    box(0, mid - h / 2, 1.22, h, "Plant 5 bugs", "single mistakes", "in the equations")
    arrow((1.22, mid), (1.42, mid))
    box(1.46, mid - h / 2, 1.06, h, "Tune", "fit the settings", "to the data")
    arrow((2.52, mid), (2.64, mid), (2.64, up), (2.82, up))
    arrow((2.52, mid), (2.64, mid), (2.64, down), (2.82, down))
    box(2.86, up - 0.28, 1.12, 0.56, "Fix one bug", "same settings", color=S["first"])
    box(2.86, down - 0.28, 1.12, 0.56, "Fix one bug", "tune again", color=S["again"])
    arrow((3.98, up), (4.1, up), (4.1, mid), (4.22, mid))
    ax.plot([3.98, 4.1, 4.1], [down, down, mid], color=S["quiet"], lw=1.4, solid_joinstyle="round")
    ax.text(4.32, mid, "Error up by\nmore than 1%?\nThen the fix\n\u201clooks worse\u201d.", fontsize=MID, va="center", linespacing=1.35)
    save(fig, "slide_method")


def main_result():
    """how often a correct fix looks worse, with the same settings and tuned again"""
    fig, axes = plt.subplots(1, 3, figsize=(WIDTH, 2.08), sharey=True)
    fig.subplots_adjust(left=0.215, right=1, top=0.89, bottom=0.01, wspace=0.06)
    rows, at = [("straight away", "one"), ("straight away", "varied"), ("re-tuned", "one"), ("re-tuned", "varied")], [0, 1, 2.75, 3.75]
    for ax, sim in zip(axes, SIMS):
        for y, (way, kind) in zip(at, rows):
            v, low, high = get(sim, kind, f"looks worse, {way}")
            ax.barh(y, v, height=0.76, color=S["first"] if way == "straight away" else S["again"], lw=0)
            ax.plot([low, high], [y, y], color=S["ink"], lw=1.3, solid_capstyle="butt")
            ax.text(high + 3, y, f"{v:.0f}%", va="center", fontsize=13, fontweight="semibold")
        ax.plot([0, 0], [-0.45, at[-1] + 0.45], color=S["quiet"], lw=0.8, zorder=5)
        ax.set_title(sim.capitalize(), pad=3)
        ax.set_xlim(0, 109)
        ax.set_ylim(at[-1] + 0.5, -0.98)
        ax.set_xticks([])
    axes[0].set_yticks(at, [KINDS[k] for _, k in rows], fontsize=10.5)
    for y, words in ((-0.79, "Same settings"), (1.96, "Tuned again")):
        axes[0].text(-0.05, y, words, transform=axes[0].get_yaxis_transform(), fontsize=11, fontweight="semibold", va="center", ha="right")
    draft(fig)
    save(fig, "slide_main_result")


def rows_of_six(ax):
    """a row for each simulator and kind of data"""
    y, at = 0, {}
    for sim in SIMS:
        for kind in KINDS:
            at[sim, kind] = y
            y += 1
        y += 0.35
    ax.set_yticks(list(at.values()), [f"{s.capitalize()}, {KINDS[k]}" for s, k in at])
    ax.set_ylim(y - 0.8, -0.5)
    ax.set_xticks([])
    return at


def why():
    """of the correct fixes that look worse when tuned again: are the other bugs enough, or the simulator's own flaws?"""
    fig, ax = plt.subplots(figsize=(WIDTH, 1.86))
    fig.subplots_adjust(left=0.24, right=1, top=0.86, bottom=0.01)
    parts = [("only the other bugs", S["steps"][4]), ("both", S["steps"][2]), ("only its own flaws", S["flaws"]), ("neither alone", S["none"])]
    for (sim, kind), y in rows_of_six(ax).items():
        others, own, both, neither = (get(sim, kind, f"of those that look worse, re-tuned, {n}")[0]
                                      for n in ("the other bugs are enough", "own flaws are enough", "both reasons", "neither reason"))
        shares, left = (others - both, both, own - both, neither), 0
        assert abs(sum(shares) - 100) < 0.01, "the four parts do not add up"
        for n, (share, (_, color)) in enumerate(zip(shares, parts)):
            ax.barh(y, share, left=left, height=0.8, color=color, edgecolor="white", linewidth=1.5)
            ax.text(left + share / 2, y, f"{share:.0f}", ha="center", va="center", fontsize=10.5, fontweight="semibold" if n == 0 else "normal", color="white" if n < 3 else S["ink"])
            left += share
    ax.set_xlim(0, 100)
    fig.legend([plt.Rectangle((0, 0), 1, 1, color=c) for _, c in parts], [n for n, _ in parts], loc="upper right", ncols=4, bbox_to_anchor=(1.012, 1.03),
               handlelength=0.9, handleheight=0.9, columnspacing=1.2, handletextpad=0.4)
    draft(fig)
    save(fig, "slide_why")


def by_bugs_left():
    """tuned again, against the number of other bugs that are still in"""
    fig, axes = plt.subplots(1, 3, figsize=(WIDTH, 2.12), sharex=True, sharey=True)
    fig.subplots_adjust(left=0.075, right=0.995, top=0.77, bottom=0.185, wspace=0.09)
    for ax, sim in zip(axes, SIMS):
        for control, color in (("clean: ", S["quiet"]), ("", S["again"])):
            for kind, dash in (("one", "-"), ("varied", (0, (2.2, 1.4)))):
                v = [get(sim, kind, f"{control}looks worse, re-tuned, {n} left")[0] for n in range(1, 6)]
                ax.plot(range(5), v, color=color, lw=2.2 if not control else 1.6, ls=dash, solid_capstyle="round", zorder=3)
                ax.plot(range(5), v, "o", ms=6 if not control else 5, mfc="white" if control else color, mec=color, mew=1.5, zorder=4, clip_on=False)
        ax.set_title(sim.capitalize(), pad=4)
        ax.set_ylim(0, 30)
        ax.set_yticks([0, 10, 20, 30], ["0", "10%", "20%", "30%"])
        ax.set_xticks(range(5))
        ax.tick_params(axis="x", labelsize=MID)
        ax.set_xlim(-0.25, 4.25)
        ax.grid(axis="y")
    axes[1].set_xlabel("other bugs still in", labelpad=2)
    dots = [plt.Line2D([], [], marker="o", ms=6, color=S["again"], lw=2.2), plt.Line2D([], [], marker="o", ms=5, mfc="white", mew=1.5, color=S["quiet"], lw=1.6)]
    dashes = [plt.Line2D([], [], color=S["ink"], lw=1.6), plt.Line2D([], [], color=S["ink"], lw=1.6, ls=(0, (2.2, 1.4)))]
    fig.legend(dots + dashes, ["measured data", "synthetic data", KINDS["one"], KINDS["varied"]], loc="upper left", ncols=4, bbox_to_anchor=(0.055, 1.035), handlelength=1.7, columnspacing=1.4, handletextpad=0.5)
    draft(fig)
    save(fig, "slide_by_bugs_left")


def loop():
    """where a loop that keeps a fix only if the match gets better comes to a stop"""
    fig, (ax, right) = plt.subplots(1, 2, figsize=(WIDTH, 1.98), sharey=True, width_ratios=[1.75, 1])
    fig.subplots_adjust(left=0.24, right=1, top=0.765, bottom=0.01, wspace=0.07)
    for (sim, kind), y in rows_of_six(ax).items():
        ends = np.mean([loop_ends(d) for d in data[sim][kind]], axis=0)
        assert abs(ends @ np.arange(6) - numbers[sim, kind, "loop, bugs left"][0]) < 1e-5, "does not match results.py"
        left = 0
        for n, share in enumerate(100 * ends):
            ax.barh(y, share, left=left, height=0.8, color=S["steps"][n], edgecolor="white", linewidth=1.5)
            if share >= 7:
                ax.text(left + share / 2, y, f"{share:.0f}", ha="center", va="center", fontsize=10.5, color="white" if n > 1 else S["ink"])
            left += share
        v, low, high = get(sim, kind, "loop ends with a blocked fix")
        right.barh(y, v, height=0.8, color=S["again"], lw=0)
        right.plot([low, high], [y, y], color=S["ink"], lw=1.3, solid_capstyle="butt")
        right.text(high + 3, y, f"{v:.0f}%", va="center", fontsize=11.5, fontweight="semibold")
    ax.set_xlim(0, 100)
    right.set_xlim(0, 118)
    at = right.get_position().x0
    fig.text(0.24, 0.965, "Bugs left at the end, % of loops", fontweight="semibold", va="center", fontsize=10.5)
    fig.text(at, 1.0, "Left with a fix that\nraises the error", fontweight="semibold", va="top", fontsize=10.5, linespacing=1.2)
    fig.legend([plt.Rectangle((0, 0), 1, 1, color=c) for c in S["steps"]], [str(n) for n in range(6)], loc="upper left", ncols=6, bbox_to_anchor=(0.225, 0.95),
               handlelength=0.9, handleheight=0.9, columnspacing=1.1, handletextpad=0.4)
    draft(fig)
    save(fig, "slide_loop")


if __name__ == "__main__":
    data = {sim: tables(RUN, sim) for sim in SIMS} if RUN != "start" else {}
    for f in (opening, hidden, method) + ((title, answer, main_result, why, by_bugs_left, loop) if data else ()):
        f()
