#!/usr/bin/env python3
"""Poster figures: one message each, readable from a metre away.

    ~/.venvs/thesis_eval/bin/python tools/thesis_eval/poster.py [names...]

Writes docs/assets/thesis/poster/<name>.svg (text kept as text, so PowerPoint
imports it as editable vectors) and a .png preview of each. Every figure is at
most 14 x 8 cm and no text is smaller than 16 pt. Draws from the same committed
data as figures.py, so it runs from a fresh clone.
"""
from __future__ import annotations

import argparse
import os
import sys
from typing import Dict, List

import numpy as np
import pandas as pd

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import figures as F  # noqa: E402  (applies the thesis style; overridden below)
import tables as T  # noqa: E402
import common as C  # noqa: E402

import matplotlib  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.ticker import FixedLocator, FuncFormatter, NullLocator  # noqa: E402

CM = 1 / 2.54
W, H = 14 * CM, 8 * CM          # the poster's figure box [in]
FS = 16                         # the smallest text on the poster [pt], legends aside
LFS = 12                        # legend text [pt]

plt.rcParams.update({
    "font.family": "sans-serif", "font.sans-serif": ["Arial", "DejaVu Sans"],
    "mathtext.fontset": "dejavusans",
    "font.size": FS, "axes.titlesize": FS + 2, "axes.labelsize": FS,
    "legend.fontsize": LFS, "legend.title_fontsize": LFS,
    "xtick.labelsize": FS, "ytick.labelsize": FS,
    "lines.linewidth": 2.2, "axes.linewidth": 1.2,
    "xtick.major.width": 1.2, "ytick.major.width": 1.2,
    "xtick.minor.width": 0.8, "ytick.minor.width": 0.8,
    "xtick.major.size": 5, "ytick.major.size": 5,
    "grid.linewidth": 0.6, "grid.alpha": 0.6,
    "legend.frameon": True, "legend.framealpha": 0.95, "legend.facecolor": "white",
    "legend.edgecolor": "0.8", "legend.fancybox": True, "legend.borderpad": 0.45,
    "legend.handlelength": 1.8, "legend.borderaxespad": 0.4,
    "legend.columnspacing": 1.2, "legend.handletextpad": 0.5, "legend.labelspacing": 0.35,
    "svg.fonttype": "none", "savefig.bbox": None, "figure.dpi": 100,
})

OUT = os.path.join(C.OUT_ROOT, "poster")
DEADLINE = "#D55E00"            # Okabe-Ito vermillion, as the failed-solve colour


#: [in] the gap the layout keeps inside the figure's edge, where the border is.
PAD = 0.1


def layout():
    """Constrained layout, kept clear of the border."""
    from matplotlib.layout_engine import ConstrainedLayoutEngine
    return ConstrainedLayoutEngine(w_pad=PAD, h_pad=PAD)


def new_fig(**kw):
    return plt.figure(figsize=(W, H), layout=layout(), **kw)


def save(fig, name: str) -> None:
    """Writes the SVG and a PNG preview."""
    os.makedirs(OUT, exist_ok=True)
    fig.savefig(os.path.join(OUT, name + ".svg"))
    fig.savefig(os.path.join(OUT, name + ".png"), dpi=200)
    plt.close(fig)
    print(f"  {name}")


def label_panels(axes, in_layout: bool = True) -> None:
    """(a), (b), ... in bold just above each panel's top-left corner, in the
    order given (row by row). in_layout=False lets a label sit in white space
    the layout would otherwise reserve for it, so the panels can grow."""
    for k, ax in enumerate(axes):
        ax.annotate(f"({chr(ord('a') + k)})", xy=(0, 1), xycoords="axes fraction",
                    xytext=(-4, 6), textcoords="offset points", ha="right",
                    va="bottom", fontsize=FS, fontweight="bold").set_in_layout(in_layout)


def ctrl_line(c: str, label: str = None, **kw) -> plt.Line2D:
    return plt.Line2D([], [], color=C.COLOUR[c], lw=3.0, label=label or C.LABEL[c], **kw)


# ------------------------------------------------------------- 1. physics --

def poster_physics() -> None:
    """Energy and momentum on the frictionless table, SQP-NMPC on the circle."""
    mir = C.series("balanced", "circle_p-mirror_sqp")
    hold = C.series("balanced", "circle_p-hold_sqp")
    if mir is None or hold is None:
        return F.skip("poster_physics", "no balanced study series")
    fig = new_fig()
    ax_e, ax_l = fig.subplots(1, 2)

    # Energy: the chaser's kinetic energy against the work the motors put in. The
    # torque is held over each 10 ms tick, so the work of a tick is that torque
    # times the joint's mean speed over it. The series hold one arm; the partner
    # mirrors it, so by symmetry it does the same work.
    t = mir["t_s"].to_numpy()
    p = sum(mir[f"tau{j}"].to_numpy()[:-1] * 0.5 * (mir[f"qd{j}"].to_numpy()[:-1] +
                                                    mir[f"qd{j}"].to_numpy()[1:])
            for j in range(3))
    work = 2.0 * np.concatenate([[0.0], np.cumsum(p * np.diff(t))]) * 1e3
    dke = (mir["ke_j"].to_numpy() - mir["ke_j"].iloc[0]) * 1e3
    resid = 100 * np.abs(dke - work).max() / np.abs(dke).max()
    ax_e.plot(t, dke, color="k", lw=3.2, label="Kinetic energy")
    ax_e.plot(t, work, color=C.COLOUR["ompc"], lw=2.2, ls=(0, (3, 1.6)), label="Motor work")
    ax_e.set_xlabel("Time [s]")
    ax_e.set_ylabel("Energy [mJ]")
    handles, _ = ax_e.get_legend_handles_labels()
    handles.append(plt.Line2D([], [], ls="none", label=f"Mismatch: {resid:.2f}%"))
    leg = ax_e.legend(handles=handles, loc="upper right")
    leg.set_zorder(10)
    ax_e.set_ylim(-2, dke.max() * 1.75)
    ax_e.set_yticks([0, 10, 20])             # none behind the legend

    # Momentum: one arm moving, the other held. What the arm gains, the bus loses.
    t = hold["t_s"].to_numpy()
    tot = hold["mom_lz"].to_numpy() * 1e3
    bus = hold["bus_lz"].to_numpy() * 1e3
    arms = tot - bus
    ax_l.plot(t, arms, color=C.COLOUR["sqp"], lw=2.2, label="Arms")
    ax_l.plot(t, bus, color=C.COLOUR["iter"], lw=2.2, label="Bus")
    # The total is round-off (about 1e-13 N m s), so it reads as exactly zero.
    ax_l.plot(t, tot, color="k", lw=3.2, label="Total")
    ax_l.set_xlabel("Time [s]")
    ax_l.set_ylabel("Angular momentum\n[mN·m·s]", linespacing=1.0)
    lim = 1.15 * np.abs(bus).max()
    ax_l.set_ylim(-1.3 * lim, 2.3 * lim)
    ax_l.set_yticks([-100, 0, 100])          # none behind the legend
    leg = ax_l.legend(loc="upper center", ncol=3, handlelength=1.2, columnspacing=0.9,
                      handletextpad=0.4, borderaxespad=0.3)
    leg.set_zorder(10)
    for ax in (ax_e, ax_l):
        ax.set_xlim(t[0], t[-1])
    print(f"    energy residual {resid:.3f} %, total momentum max "
          f"{np.abs(hold['mom_lz']).max():.2e}, bus max {np.abs(bus).max():.0f} mN m s")
    label_panels([ax_e, ax_l])
    save(fig, "poster_physics")


# ------------------------------------------------------------ 2. tracking --

def _live_rmse(shape: str) -> Dict[str, float]:
    live = C.live_summary()
    d = C.at_nominal(live[(live["source"] == "ekf") & (live["shape"] == shape)])
    return d.groupby("tag")["rmse_mm"].mean().to_dict()


def _rmse_label(c: str, v: float) -> str:
    return f"{C.LABEL[c]}: RMSE {v:.1f} mm" if v < 10 else f"{C.LABEL[c]}: RMSE {v:.0f} mm"


def _rmse_table(fig, ax, cols) -> None:
    """A small table in place of a legend: each controller's name in its own
    colour and its live RMSE, one column per (header, {tag: rmse}) in `cols`,
    then the reference's line style. Laid out in points from the left-centre of
    `ax` (an empty axes), after the layout has placed it, and kept out of the
    layout so it cannot move it again."""
    from matplotlib.transforms import Affine2D

    fig.draw_without_rendering()                    # runs the constrained layout
    pos = ax.get_position()
    w_in, h_in = fig.get_size_inches()
    pt = (Affine2D().scale(1 / 72).translate(pos.x0 * w_in, (pos.y0 + pos.height / 2) * h_in)
          + fig.dpi_scale_trans)                    # (x, y) [pt] from that anchor

    def put(x, y, text, **kw):
        fig.text(x, y, text, transform=pt, fontsize=LFS, va="center", **kw).set_in_layout(False)

    def rule(x0, x1, y, **kw):
        ln = plt.Line2D([x0, x1], [y, y], transform=pt, **kw)
        ln.set_in_layout(False)
        fig.add_artist(ln)

    one = len(cols) == 1        # one column: units on each value; more: in the title
    rows = [c for c in C.CTRL if any(c in r for _, r in cols)]
    row = 17.0                                      # [pt] row pitch
    x_val = [112.0] if one else [98.0 + 40.0 * k for k in range(len(cols))]  # right edges
    right = x_val[-1]
    top = row * (len(rows) + 3) / 2
    put(0, top, "Live tracking error" if one else "Live tracking RMSE [mm]",
        fontstyle="italic", color="0.3")
    put(0, top - row, "Controller", fontweight="bold")
    for x, (head, _) in zip(x_val, cols):
        put(x, top - row, head, fontweight="bold", ha="right")
    rule(0, right, top - row * 1.55, color="0.6", lw=1.0)
    for k, c in enumerate(rows):
        y = top - row * (k + 2.1)
        put(0, y, C.LABEL[c], color=C.COLOUR[c], fontweight="bold")
        for x, (_, r) in zip(x_val, cols):
            v = r.get(c, float("nan"))
            txt = f"{v:.1f}" if v < 10 else f"{v:.0f}"
            put(x, y, txt + " mm" if one else txt, ha="right")
    y = top - row * (len(rows) + 2.3)
    rule(0, right, y + row * 0.6, color="0.6", lw=1.0)
    rule(1, 25, y, color="k", ls=":", lw=2.4)
    put(31, y, "Reference")


def _track_panels(shape: str, corner_zoom: bool, ax_xy, ax_z, zoom_aspect: float = 1.0,
                  compact: bool = False) -> bool:
    """One shape's last live lap at true scale on `ax_xy`, a true-scale zoom on
    `ax_z` (`zoom_aspect` times as wide as it is tall), and a scale bar under
    each. compact=True keeps everything inside the panels, so the layout gives
    them the height the bars took: the lap is labelled with the shape's size,
    and the zoom's bar goes in its emptiest corner. Returns False when there is
    no data."""
    tr = F.derived(f"track_{shape}.csv")
    if tr is None:
        return False
    paths, ref = [], None
    for c in F.DRAW_ORDER:
        s = tr[tr["tag"] == c]
        if s.empty:
            continue
        lap = s[s["t_s"] >= s["t_s"].iloc[-1] - F.LAP_S]
        if ref is None or c == "sqp":
            ref = lap[["ref_x", "ref_y"]].to_numpy()
        paths.append((c, lap[["ee_x", "ee_y"]].to_numpy()))
    paths = [(c, ee, F._path_deviation(ref, ee)) for c, ee in paths]
    trim = [(c, ee[10:-10], dev[10:-10]) for c, ee, dev in paths]
    centre, half = F._zoom_box(ref, trim, corner_zoom)
    mm = 1e3
    o = ref.mean(axis=0)            # the shape's centre, so the axes read in mm about it
    for ax, org in ((ax_xy, o), (ax_z, centre)):
        ax.plot((ref[:, 0] - org[0]) * mm, (ref[:, 1] - org[1]) * mm, color="k", ls=":",
                lw=2.4, zorder=6)
        for c, ee, _ in paths:
            ax.plot((ee[:, 0] - org[0]) * mm, (ee[:, 1] - org[1]) * mm, color=C.COLOUR[c],
                    lw=F.ctrl_lw(c, 2.0), zorder=F.ctrl_z(c))
        ax.set_aspect("equal", adjustable="box")
        ax.set_xticks([])
        ax.set_yticks([])
        ax.grid(False)
    ext = 1.08 * np.abs(np.concatenate([ee for _, ee, _ in paths] + [ref]) - o).max() * mm
    h = half * mm
    zc = (centre - o) * mm
    # A wide zoom keeps the square one's area, so its box on the lap stays small.
    hx, h = h * zoom_aspect ** 0.5, h / zoom_aspect ** 0.5
    ext = max(ext, 1.04 * max(abs(zc[0]) + hx, abs(zc[1]) + h))   # zoom box inside
    ax_xy.set_xlim(-ext, ext)
    ax_xy.set_ylim(-ext, ext)
    ax_z.set_xlim(-hx, hx)
    ax_z.set_ylim(-h, h)
    frame = "0.35"
    ax_xy.add_patch(plt.Rectangle((zc[0] - hx, zc[1] - h), 2 * hx, 2 * h, fill=False,
                                  ec=frame, lw=2.0, zorder=8))
    for ax in (ax_xy, ax_z):
        for sp in ax.spines.values():
            sp.set_visible(ax is ax_z)
            sp.set_color(frame)
            sp.set_linewidth(2.0)

    def scale_bar(ax, xspan: float, yspan: float, length: float) -> None:
        """A bar of `length` mm under the right end of a panel whose half-width
        and half-height are `xspan` and `yspan` mm, its label beside it."""
        y = -yspan * 1.28
        ax.plot([xspan - length, xspan], [y, y], color="k", lw=3.0, solid_capstyle="butt",
                clip_on=False, zorder=9)
        ax.text(xspan - length - yspan * 0.06, y, f"{length:g} mm", ha="right",
                va="center", zorder=9)

    nice = lambda v: min((10.0 ** np.floor(np.log10(v)) * m for m in (1, 2, 5)),
                         key=lambda b: abs(b - v))
    if not compact:
        scale_bar(ax_xy, ext, ext, nice(ext * 0.6))
        scale_bar(ax_z, hx, h, nice(hx * 0.5))
        return True

    # The lap: the shape's name, bold, and its size under it, to its left.
    size = (ref.max(axis=0) - ref.min(axis=0)) * mm
    dims = (f"{size[0] / 10:.0f} × {size[1] / 10:.0f} cm" if shape == "rectangle"
            else f"Ø {size.mean() / 10:.0f} cm")
    ax_xy.set_ylabel(dims, fontsize=FS, labelpad=4)
    ax_xy.annotate(shape.capitalize(), xy=(0, 0.5), xycoords="axes fraction",
                   xytext=(-4 - FS - 8, 0), textcoords="offset points", rotation=90,
                   ha="center", va="bottom", rotation_mode="anchor", fontsize=FS + 2,
                   fontweight="bold")
    # The zoom: a bar with its label above it, in whichever corner the paths
    # leave emptiest. Sizes as fractions of the panel: the label is about 16 pt
    # tall and 1.6 cm wide on a panel about 3.5 cm tall and 6.5 cm wide.
    pts = np.concatenate([(ee - centre) * mm for _, ee, _ in paths] + [(ref - centre) * mm])
    length = nice(hx * 0.35)
    m, th, lw = 0.06 * h, 0.45 * h, 0.75 * hx
    wide = max(length, lw)
    best = None
    for sx in (1, -1):
        for sy in (-1, 1):
            x1 = sx * (hx - m) if sx > 0 else -hx + m + wide
            yb = -h + m if sy < 0 else h - m - th
            box = (x1 - wide - m, x1 + m, yb - m, yb + th + m)
            n = int(((pts[:, 0] > box[0]) & (pts[:, 0] < box[1]) &
                     (pts[:, 1] > box[2]) & (pts[:, 1] < box[3])).sum())
            if best is None or n < best[0]:
                best = (n, x1, yb)
    _, x1, yb = best
    xc = x1 - wide / 2
    ax_z.plot([xc - length / 2, xc + length / 2], [yb + 0.04 * h] * 2, color="k", lw=3.0,
              solid_capstyle="butt", zorder=9)
    ax_z.text(xc, yb + 0.1 * h, f"{length:g} mm", ha="center", va="bottom", zorder=9)
    return True


def _poster_track(shape: str, corner_zoom: bool) -> None:
    name = f"poster_track_{shape}"
    fig = plt.figure(figsize=(W, 6.6 * CM), layout=layout())
    gs = fig.add_gridspec(1, 3, width_ratios=[1.0, 1.0, 0.98])
    ax_xy, ax_z = fig.add_subplot(gs[0, 0]), fig.add_subplot(gs[0, 1])
    ax_leg = fig.add_subplot(gs[0, 2])
    ax_leg.axis("off")
    if not _track_panels(shape, corner_zoom, ax_xy, ax_z):
        plt.close(fig)
        return F.skip(name, F.NO_DERIVED)
    ax_xy.set_title("One lap", fontweight="bold")
    ax_z.set_title("Zoom", fontweight="bold")
    rmse = _live_rmse(shape)
    label_panels([ax_xy, ax_z])
    _rmse_table(fig, ax_leg, [("RMSE", rmse)])
    print("    " + ", ".join(f"{C.LABEL[c]} {rmse[c]:.2f}" for c in C.CTRL if c in rmse))
    save(fig, name)


def poster_track_rectangle() -> None:
    _poster_track("rectangle", corner_zoom=True)


def poster_track_circle() -> None:
    _poster_track("circle", corner_zoom=False)


#: [cm] the stacked tracking figure's height (the poster allows it 12 cm), and
#: how much wider than tall its zoom panels are: they take the width the
#: square lap panels leave.
TRACK_STACK_H = 12.0
ZOOM_ASPECT = 1.6


def _rmse_table_split(fig, ax, cols) -> None:
    """The RMSE table in two halves side by side, centred on `ax` (an empty
    axes along the bottom), with the title and the reference's line style on a
    line above them. Laid out in points after the layout has placed `ax`."""
    from matplotlib.transforms import Affine2D

    fig.draw_without_rendering()
    pos = ax.get_position()
    w_in, h_in = fig.get_size_inches()
    pt = (Affine2D().scale(1 / 72).translate((pos.x0 + pos.width / 2) * w_in,
                                             pos.y1 * h_in)
          + fig.dpi_scale_trans)                    # (x, y) [pt] from its top centre

    def put(x, y, text, **kw):
        fig.text(x, y, text, transform=pt, fontsize=LFS, va="center", **kw).set_in_layout(False)

    def rule(x0, x1, y, **kw):
        ln = plt.Line2D([x0, x1], [y, y], transform=pt, **kw)
        ln.set_in_layout(False)
        fig.add_artist(ln)

    rows = [c for c in C.CTRL if any(c in r for _, r in cols)]
    halves = [rows[:(len(rows) + 1) // 2], rows[(len(rows) + 1) // 2:]]
    row, name_w, col_w, gap = 16.0, 76.0, 40.0, 34.0    # [pt]
    half_w = name_w + col_w * len(cols)
    x0 = -(2 * half_w + gap) / 2
    top = row * 0.1
    put(x0, top, "Live tracking RMSE [mm]", fontstyle="italic", color="0.3")
    rule(-x0 - 98, -x0 - 74, top, color="k", ls=":", lw=2.4)
    put(-x0 - 68, top, "Reference")
    for k, half in enumerate(halves):
        xl = x0 + k * (half_w + gap)
        put(xl, top - row, "Controller", fontweight="bold")
        for j, (head, _) in enumerate(cols):
            put(xl + name_w + col_w * (j + 1), top - row, head, fontweight="bold", ha="right")
        rule(xl, xl + half_w, top - row * 1.55, color="0.6", lw=1.0)
        for i, c in enumerate(half):
            y = top - row * (i + 2.1)
            put(xl, y, C.LABEL[c], color=C.COLOUR[c], fontweight="bold")
            for j, (_, r) in enumerate(cols):
                v = r.get(c, float("nan"))
                put(xl + name_w + col_w * (j + 1), y, f"{v:.1f}" if v < 10 else f"{v:.0f}",
                    ha="right")


def poster_track() -> None:
    """The rectangle above the circle: a square lap panel and a wide zoom per
    row, shared column titles, and the RMSE table split in two along the
    bottom, so the panels get the rest of the height."""
    fig = plt.figure(figsize=(W, TRACK_STACK_H * CM), layout=layout())
    gs = fig.add_gridspec(3, 2, width_ratios=[1.0, ZOOM_ASPECT],
                          height_ratios=[1.0, 1.0, 0.6])
    ax_leg = fig.add_subplot(gs[2, :])
    ax_leg.axis("off")
    cols, panels = [], []
    for i, (shape, corner) in enumerate((("rectangle", True), ("circle", False))):
        ax_xy, ax_z = fig.add_subplot(gs[i, 0]), fig.add_subplot(gs[i, 1])
        panels += [ax_xy, ax_z]
        if not _track_panels(shape, corner, ax_xy, ax_z, zoom_aspect=ZOOM_ASPECT,
                             compact=True):
            plt.close(fig)
            return F.skip("poster_track", F.NO_DERIVED)
        if i == 0:
            ax_xy.set_title("One lap", fontweight="bold")
            ax_z.set_title("Zoom", fontweight="bold")
        cols.append(("Rect." if shape == "rectangle" else "Circle", _live_rmse(shape)))
    label_panels(panels, in_layout=False)
    _rmse_table_split(fig, ax_leg, cols)
    save(fig, "poster_track")


# ------------------------------------------------------------ 3. tradeoff --

def _tradeoff_panel(ax, sp: pd.DataFrame) -> bool:
    """One shape's live speed cells on `ax`: RMSE against torque effort, a line
    per controller through its speeds. Returns whether any repeat entered safe
    mode."""
    safe = False
    for c in F.DRAW_ORDER:
        d = sp[sp["tag"] == c].groupby("speed").agg(
            x=("tau2_int_win", "mean"), y=("rmse_mm", "mean"),
            safe=("safe_ticks", "max")).reset_index().sort_values("speed")
        if d.empty:
            continue
        ax.plot(d["x"], d["y"], color=C.COLOUR[c], lw=F.ctrl_lw(c, 2.0), marker=C.MARKER[c],
                ms=9, mec="k", mew=0.8, zorder=F.ctrl_z(c))
        bad = d[d["safe"] > 0]
        if len(bad):
            safe = True
            ax.plot(bad["x"], bad["y"], ls="none", marker="x", ms=13, mew=2.6, color="k",
                    zorder=9)
        if c == "sqp":
            for k, (_, r) in enumerate(d.iterrows()):
                # Below the point while the curve is flat; left of it once it climbs.
                climb = k > 0 and r["y"] > 3 * d["y"].iloc[0]
                ax.annotate(f"{r['speed']:g}×", (r["x"], r["y"]),
                            xytext=(-11, 0) if climb else (0, -9), textcoords="offset points",
                            ha="right" if climb else "center", va="center" if climb else "top",
                            color=C.COLOUR[c], fontweight="bold", zorder=10)
        print(f"    {C.LABEL[c]}: " + ", ".join(f"{r['speed']:g}x {r['y']:.2f} mm "
                                                 f"{r['x']:.3g}" for _, r in d.iterrows()))
    ax.set_xscale("log")
    ax.set_yscale("log")
    ax.xaxis.set_major_locator(matplotlib.ticker.LogLocator(numticks=4))
    ax.xaxis.set_major_formatter(FuncFormatter(lambda v, _p: f"{v:g}"))
    ax.xaxis.set_minor_formatter(matplotlib.ticker.NullFormatter())
    return safe


def poster_tradeoff() -> None:
    """The rectangle and the circle side by side, one y scale: what each
    controller's accuracy costs in torque as the trajectory speeds up."""
    live = C.live_summary()
    if live is None:
        return F.skip("poster_tradeoff", "no live run collected")
    fig = new_fig()
    axes = fig.subplots(1, 2, sharey=True)
    safe = False
    for ax, shape in zip(axes, ("rectangle", "circle")):
        print(f"   {shape}")
        sp = C.at_nominal(live[(live["source"] == "ekf") & (live["shape"] == shape)],
                          but="speed")
        safe |= _tradeoff_panel(ax, sp)
        ax.set_title(shape.capitalize(), fontweight="bold")
    ax0 = axes[0]
    ax0.set_ylabel("Tracking RMSE [mm]")
    F.plain_log_y(ax0)
    ax0.yaxis.set_minor_formatter(matplotlib.ticker.NullFormatter())
    ax0.set_ylim(ax0.get_ylim()[0] / 2.2, ax0.get_ylim()[1])
    fig.supxlabel("Torque effort ∫|τ|² dt [N²·m²·s]", fontsize=FS)
    ax0.annotate("Better", xy=(0.05, 0.05), xytext=(0.24, 0.3), xycoords="axes fraction",
                 textcoords="axes fraction", ha="center", va="center", fontweight="bold",
                 arrowprops=dict(arrowstyle="-|>,head_width=0.4,head_length=0.7", lw=2.2,
                                 color="0.3"), color="0.3")
    handles = [ctrl_line(c, marker=C.MARKER[c], ms=9, mec="k") for c in C.CTRL]
    if safe:
        handles.append(plt.Line2D([], [], ls="none", marker="x", ms=12, mew=2.6, color="k",
                                  label="Safe mode"))
    fig.legend(handles=handles, loc="outside upper center", ncol=5, columnspacing=1.0,
               handlelength=1.6, handletextpad=0.4)
    label_panels(axes)
    save(fig, "poster_tradeoff")


# -------------------------------------------------------------- 4. timing --

#: The quantiles a box and its whiskers stand for: the box 25-75 %, the
#: whiskers 1-99 %; the longest tick is drawn on its own.
BOX_Q = {"whislo": 0.01, "q1": 0.25, "med": 0.5, "q3": 0.75, "whishi": 0.99}


def _timing_sets():
    """[(title, subtitle, {tag: box stats [ms]})]: every control tick of the live
    stack on the DGX, and of the Orin Nano with cold-start QPs at caps 17/18, as
    the quantiles of each pooled tick histogram plus its exact longest tick."""
    out = []
    live = C.live_summary()
    lh = C.read_tick_hist(os.path.join(C.LIVE_DIR, C.LIVE_RUN, "tick_hist.json"))
    if live is not None and lh:
        out.append(("DGX", "live ROS 2 stack", lh))
    base = os.path.join(C.DATA_ROOT, "machines", "orin_nano_cold_cap17_18", "jetson_timing")
    h = C.read_tick_hist(os.path.join(base, "tick_hist.json"))
    if h:
        out.append(("Orin Nano", "Jetson, testbench", h))
    sets = []
    for title, sub, hist in out:
        stats = {}
        for c in C.CTRL:
            if c in hist and hist[c]["n"]:
                st = {k: T._hist_quantile(hist[c], q) / 1e3 for k, q in BOX_Q.items()}
                st["max"] = float(hist[c]["max"]) / 1e3
                stats[c] = st
        sets.append((title, sub, stats))
    return sets


def _ms(v, _pos=None) -> str:
    """A tick label in ms, as a plain decimal (0.01, 0.1, 1, 10)."""
    return f"{v:g}"


JETSON_HATCH = "//////"
JETSON_SHADE = "0.94"        # the Jetson half-rows' background
ROW_TAG = "0.6"              # the DGX / Jetson tags
ROW_TAG_FS = 14              # [pt]



def poster_timing() -> None:
    """Box and whisker per controller, the DGX (solid) above the Orin Nano
    (hatched) in each row, the longest tick a diamond, against the 10 ms
    deadline. The SQP-NMPC row names the two machines with arrows."""
    sets = _timing_sets()
    if not sets:
        return F.skip("poster_timing", "no tick histograms")
    legend_name = {"DGX": "DGX: live ROS 2 stack",
                   "Orin Nano": "Jetson: Orin Nano, testbench"}
    short_name = {"DGX": "DGX", "Orin Nano": "Jetson"}
    fig = new_fig()
    ax = fig.add_subplot()
    rows = list(reversed(C.CTRL))           # SQP-NMPC on top
    off = {0: 0.25, 1: -0.25} if len(sets) == 2 else {0: 0.0}
    deadline = C.PERIOD_US / 1e3
    for k, (title, _, stats) in enumerate(sets):
        hatched = k == 1
        for i, c in enumerate(rows):
            if c not in stats:
                continue
            st, y, col = stats[c], i + off[k], C.COLOUR[c]
            art = ax.bxp([dict(st, fliers=[])], positions=[y], widths=0.32, vert=False,
                         patch_artist=True, showfliers=False, manage_ticks=False,
                         boxprops=dict(lw=1.6, ec=col if hatched else "k",
                                       fc="white" if hatched else col),
                         medianprops=dict(color="k", lw=2.6),
                         whiskerprops=dict(color=col, lw=2.2,
                                           ls=(0, (2.2, 1.4)) if hatched else "-"),
                         capprops=dict(color=col, lw=2.2))
            for bx in art["boxes"]:
                bx.set_zorder(4)
                if hatched:
                    bx.set_hatch(JETSON_HATCH)
            # The longest tick: a diamond filled as its box is (a scatter, as a
            # line marker cannot be hatched).
            ax.scatter([st["max"]], [y], marker="D", s=8 ** 2,
                       fc="white" if hatched else col, ec=col if hatched else "k",
                       lw=1.4, hatch=JETSON_HATCH if hatched else None, zorder=6)
            if hatched:
                # The Jetson's half of the row, shaded across the whole axis.
                ax.axhspan(i - 0.5, i, color=JETSON_SHADE, lw=0, zorder=0)
            # Which machine the half-row is, at its left end.
            ax.text(0.008, y, short_name.get(title, title), transform=ax.get_yaxis_transform(),
                    ha="left", va="center", color=ROW_TAG, fontsize=ROW_TAG_FS, zorder=5)
    ax.axvline(deadline, color=DEADLINE, lw=3.0, zorder=7)
    ax.text(deadline * 1.25, (len(rows) - 1) / 2, "Deadline", color=DEADLINE,
            ha="left", va="center", rotation=90, fontweight="bold")
    ax.set_xscale("log")
    ax.set_xlim(1.5e-3, 3e1)        # room on the left for the DGX / JTSN tags
    ax.xaxis.set_major_locator(FixedLocator([0.01, 0.1, 1, 10]))
    ax.xaxis.set_major_formatter(FuncFormatter(_ms))
    # Minor ticks at 2-9 of each decade show the log spacing.
    ax.xaxis.set_minor_locator(matplotlib.ticker.LogLocator(subs=np.arange(2, 10)))
    ax.xaxis.set_minor_formatter(matplotlib.ticker.NullFormatter())
    ax.tick_params(axis="x", which="minor", length=3.5)
    ax.set_axisbelow(True)
    ax.set_yticks(range(len(rows)), [C.LABEL[c] for c in rows])
    for lab, c in zip(ax.get_yticklabels(), rows):
        lab.set_color(C.COLOUR[c])
        lab.set_fontweight("bold")
    ax.tick_params(axis="y", length=0)
    ax.set_ylim(-0.5, len(rows) - 0.5)
    ax.grid(axis="y", visible=False)
    ax.set_xlabel("Control tick time [ms]")
    ax.spines["left"].set_visible(False)
    patch = matplotlib.patches.Patch
    handles = [patch(fc="0.45", ec="k", lw=1.4, label=legend_name["DGX"]),
               patch(fc="white", ec="k", lw=1.4, hatch=JETSON_HATCH,
                     label=legend_name["Orin Nano"]),
               plt.Line2D([], [], color="0.3", lw=2.0, marker="|", ms=9, mew=2.0,
                          label="Whiskers: 1–99th pct."),
               plt.Line2D([], [], ls="none", marker="D", ms=7, mfc="0.45", mec="k",
                          mew=1.2, label="Longest tick")]
    fig.legend(handles=handles, loc="outside upper center", ncol=2, handlelength=1.4)
    save(fig, "poster_timing")


POSTERS = {
    "physics": poster_physics,
    "track": poster_track,
    "track_rectangle": poster_track_rectangle,
    "track_circle": poster_track_circle,
    "tradeoff": poster_tradeoff,
    "timing": poster_timing,
}


def main(argv: List[str] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("figures", nargs="*", help=f"any of {list(POSTERS)} (default: all)")
    args = ap.parse_args(argv)
    C.set_variant("tuned")
    bad = [n for n in args.figures if n not in POSTERS]
    if bad:
        sys.exit(f"unknown figures {bad}; choose from {list(POSTERS)}")
    print(f"writing to {OUT}")
    for n in args.figures or POSTERS:
        POSTERS[n]()
    return 0


if __name__ == "__main__":
    sys.exit(main())
