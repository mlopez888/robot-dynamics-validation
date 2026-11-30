"""Render the committed synthetic shoulder-release motion as a standalone SVG."""
import csv
import math
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
INPUT = ROOT / "data/calibration/training/shoulder_release.csv"
OUTPUT = ROOT / "docs/figures/shoulder-release.svg"
WIDTH, HEIGHT = 920, 440
LEFT, RIGHT, TOP, BOTTOM = 86, 28, 92, 67


def main():
    with INPUT.open(newline="") as source:
        reader = csv.DictReader(source)
        if reader.fieldnames != ["time_s", "q1_rad", "q2_rad", "w1_rad_s", "w2_rad_s"]:
            raise ValueError("unexpected trajectory columns")
        rows = [(float(row["time_s"]), float(row["q1_rad"]), float(row["q2_rad"]))
                for row in reader]
    if len(rows) < 2 or any(not all(math.isfinite(v) for v in row) for row in rows):
        raise ValueError("trajectory must contain finite samples")
    if rows[0][0] != 0 or any(b[0] <= a[0] for a, b in zip(rows, rows[1:])):
        raise ValueError("trajectory times must start at zero and increase")

    ymax = math.ceil(max(max(q1, q2) for _, q1, q2 in rows) * 5) / 5
    ymin = math.floor(min(min(q1, q2) for _, q1, q2 in rows) * 5) / 5
    if ymax == ymin:
        ymax += 0.2
    xmax = rows[-1][0]
    inner_w, inner_h = WIDTH - LEFT - RIGHT, HEIGHT - TOP - BOTTOM
    x = lambda t: LEFT + t / xmax * inner_w
    y = lambda q: TOP + (ymax - q) / (ymax - ymin) * inner_h
    lines = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {WIDTH} {HEIGHT}" role="img" aria-labelledby="title desc">',
        '<title id="title">Two-link shoulder-release trajectory</title>',
        '<desc id="desc">Synthetic, unwrapped joint angles q1 and q2 over 1.5 seconds. q1 is absolute from downward; q2 is relative to link 1.</desc>',
        '<rect width="100%" height="100%" fill="#0b1220"/>',
        '<text x="86" y="39" fill="#f4f7fb" font-family="sans-serif" font-size="23" font-weight="700">Two-link shoulder release</text>',
        '<text x="86" y="62" fill="#a8b8ce" font-family="sans-serif" font-size="13">Synthetic observation · continuous joint angles · 1.5 s</text>',
    ]
    for n in range(7):
        value = ymin + n * (ymax - ymin) / 6
        py = y(value)
        lines.append(f'<line x1="{LEFT}" y1="{py:.2f}" x2="{WIDTH-RIGHT}" y2="{py:.2f}" stroke="#26354c"/>')
        lines.append(f'<text x="{LEFT-13}" y="{py+4:.2f}" text-anchor="end" fill="#a8b8ce" font-family="sans-serif" font-size="12">{value:.2f}</text>')
    for n in range(7):
        value = xmax * n / 6
        px = x(value)
        lines.append(f'<line x1="{px:.2f}" y1="{TOP}" x2="{px:.2f}" y2="{HEIGHT-BOTTOM}" stroke="#26354c"/>')
        lines.append(f'<text x="{px:.2f}" y="{HEIGHT-BOTTOM+22}" text-anchor="middle" fill="#a8b8ce" font-family="sans-serif" font-size="12">{value:.2f}</text>')
    lines += [
        f'<line x1="{LEFT}" y1="{TOP}" x2="{LEFT}" y2="{HEIGHT-BOTTOM}" stroke="#8293a9"/>',
        f'<line x1="{LEFT}" y1="{HEIGHT-BOTTOM}" x2="{WIDTH-RIGHT}" y2="{HEIGHT-BOTTOM}" stroke="#8293a9"/>',
    ]
    for column, color in ((1, "#5fe1db"), (2, "#ffb57a")):
        points = " ".join(f"{x(row[0]):.2f},{y(row[column]):.2f}" for row in rows)
        lines.append(f'<polyline fill="none" stroke="{color}" stroke-width="3" stroke-linecap="round" stroke-linejoin="round" points="{points}"/>')
    lines += [
        '<line x1="685" y1="47" x2="712" y2="47" stroke="#5fe1db" stroke-width="3"/>',
        '<text x="720" y="51" fill="#f4f7fb" font-family="sans-serif" font-size="13">q1 · shoulder</text>',
        '<line x1="685" y1="70" x2="712" y2="70" stroke="#ffb57a" stroke-width="3"/>',
        '<text x="720" y="74" fill="#f4f7fb" font-family="sans-serif" font-size="13">q2 · elbow</text>',
        f'<text x="{LEFT+inner_w/2:.2f}" y="{HEIGHT-15}" text-anchor="middle" fill="#ced9e6" font-family="sans-serif" font-size="14">Time (s)</text>',
        '<text x="22" y="237" transform="rotate(-90 22 237)" text-anchor="middle" fill="#ced9e6" font-family="sans-serif" font-size="14">Angle (rad)</text>',
        '</svg>',
    ]
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text("\n".join(lines) + "\n")
    print(OUTPUT)


if __name__ == "__main__":
    main()
