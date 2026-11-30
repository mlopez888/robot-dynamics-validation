"""Regenerate simulated control and coupled-convergence SVGs from the CLIs.

Python 3 standard library only; run after building the two executables.
"""
import argparse
import math
from pathlib import Path

from control_experiments import run, summarize
from two_link_reference import trajectory
from validate_two_link import CASES, cpp, errors


ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "docs/figures"
BG, FG, MUTED, GRID = "#0b1220", "#f4f7fb", "#bdcce0", "#35465e"
CYAN, ORANGE = "#5fe1db", "#ffb57a"


def start(width, height, title, desc):
    return [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {height}" role="img" aria-labelledby="title desc">',
            f'<title id="title">{title}</title>', f'<desc id="desc">{desc}</desc>',
            f'<rect width="100%" height="100%" fill="{BG}"/>']


def text(x, y, value, size=14, color=FG, anchor="start"):
    return f'<text x="{x}" y="{y}" text-anchor="{anchor}" fill="{color}" font-family="sans-serif" font-size="{size}">{value}</text>'


def line(x1, y1, x2, y2, color=GRID, width=1, dash=""):
    return f'<line x1="{x1:.2f}" y1="{y1:.2f}" x2="{x2:.2f}" y2="{y2:.2f}" stroke="{color}" stroke-width="{width}"{dash}/>'


def curve(points, color, dash=""):
    coords = " ".join(f"{x:.2f},{y:.2f}" for x, y in points)
    return f'<polyline points="{coords}" fill="none" stroke="{color}" stroke-width="2.5" stroke-linejoin="round"{dash}/>'


def save(name, parts):
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / name).write_text("\n".join(parts + ["</svg>", ""]), encoding="utf-8")
    print(OUT / name)


def control(exe):
    runs = [("Generous", (100, 100)), ("Tight", (0.5, 0.3))]
    svg = start(1000, 760, "Simulated controlled tracking comparison",
                "Two simulated two-link RK4 runs over two seconds. Each panel shows target dashed and actual solid q1 and q2 angles in radians. Generous limits 100 and 100 newton metres, overall angle RMSE 0.08798 radians. Tight limits 0.5 and 0.3 newton metres, RMSE 0.14738 radians.")
    svg += [text(74, 39, "Simulated controlled tracking", 25),
            text(74, 64, "RK4 · 2 s · target dashed, actual solid · angle RMSE excludes initial row", 14, MUTED)]
    for idx, (name, limits) in enumerate(runs):
        rows = run(str(exe), limits)
        rmse = summarize(rows, limits)["angle_rmse_rad"]
        top = 125 + idx * 310
        left, right, bottom = 90, 945, top + 225
        low, high = -0.35, 0.45
        x = lambda t: left + t / 2 * (right-left)
        y = lambda q: bottom - (q-low)/(high-low)*(bottom-top)
        svg += [text(left, top-38, f"{name} limits: τ1 = {limits[0]:g} N·m, τ2 = {limits[1]:g} N·m", 17),
                text(right, top-38, f"Overall angle RMSE = {rmse:.5f} rad", 15, FG, "end")]
        for q in (-0.2, 0, 0.2, 0.4):
            svg += [line(left, y(q), right, y(q)), text(left-9, y(q)+4, f"{q:.1f}", 12, MUTED, "end")]
        for t in (0, 0.5, 1, 1.5, 2):
            svg += [line(x(t), top, x(t), bottom), text(x(t), bottom+21, f"{t:g}", 12, MUTED, "middle")]
        for actual, target, color in (("q1_rad", "q1_ref_rad", CYAN), ("q2_rad", "q2_ref_rad", ORANGE)):
            svg.append(curve([(x(r["time_s"]), y(r[target])) for r in rows], color, ' stroke-dasharray="7 5"'))
            svg.append(curve([(x(r["time_s"]), y(r[actual])) for r in rows], color))
        svg += [text((left+right)/2, bottom+44, "Time (s)", 14, FG, "middle"),
                text(28, top+120, "Angle (rad)", 14)]
    svg += [line(635, 729, 660, 729, CYAN, 3), text(665, 734, "q1 shoulder", 13),
            line(770, 729, 795, 729, ORANGE, 3), text(800, 734, "q2 elbow", 13)]
    save("controlled-tracking.svg", svg)


def convergence(exe):
    p, initial = CASES[0][1:]
    ref = list(trajectory(p, initial, 1.0, 4000))[-1]
    series = {}
    for method in ("euler", "rk4"):
        series[method] = [(1/steps, errors(cpp(str(exe), p, initial, method, 1.0, steps)[-1][1:], ref)[0])
                          for steps in (25, 50, 100, 200)]
    svg = start(920, 520, "Coupled two-link time-step convergence",
                "Final maximum angle error in radians versus time step in seconds for one-second coupled motion. Euler errors at 0.04, 0.02, 0.01, 0.005 seconds are approximately 0.06657, 0.03312, 0.01671, 0.008419. RK4 errors are approximately 0.0001222, 0.000005169, 0.0000002361, 0.00000001193.")
    svg += [text(90, 43, "Final angle error by time step", 25),
            text(90, 68, "Specified one-second coupled motion · C++ vs independent Python reference", 14, MUTED)]
    left, right, top, bottom = 110, 865, 105, 421
    x = lambda dt: left + (math.log2(dt/.005)/3)*(right-left)
    y = lambda e: bottom - (math.log10(e)+8)/7*(bottom-top)
    for power in range(-8, 0):
        yy = y(10**power)
        svg += [line(left, yy, right, yy), text(left-12, yy+4, f"1e{power}", 12, MUTED, "end")]
    for dt in (.005, .01, .02, .04):
        xx = x(dt)
        svg += [line(xx, top, xx, bottom), text(xx, bottom+22, f"{dt:g}", 12, MUTED, "middle")]
    for method, color in (("euler", ORANGE), ("rk4", CYAN)):
        pts = [(x(dt), y(err)) for dt, err in series[method]]
        svg.append(curve(pts, color))
        svg.extend(f'<circle cx="{px:.2f}" cy="{py:.2f}" r="5" fill="{color}"/>' for px, py in pts)
    svg += [text(485, 482, "Time step dt (s)", 15, FG, "middle"),
            '<text x="28" y="263" transform="rotate(-90 28 263)" text-anchor="middle" fill="#f4f7fb" font-family="sans-serif" font-size="15">Final max angle error (rad), log scale</text>',
            line(670, 85, 695, 85, ORANGE, 3), text(700, 90, "Euler", 13),
            line(770, 85, 795, 85, CYAN, 3), text(800, 90, "RK4", 13)]
    save("two-link-convergence.svg", svg)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--controlled", default="./build-review/controlled_two_link")
    parser.add_argument("--two-link", default="./build-review/two_link")
    args = parser.parse_args()
    control(args.controlled)
    convergence(args.two_link)


if __name__ == "__main__":
    main()
