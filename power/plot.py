"""Render one sysid power log as an offline SVG. Requires only Python 3."""
import argparse
import csv
from html import escape
import math
from pathlib import Path

parser = argparse.ArgumentParser()
parser.add_argument("log", type=Path)
parser.add_argument("output", type=Path)
parser.add_argument("--motor", type=int, default=0, help="MuJoCo actuator index")
parser.add_argument("--title", default="电池与电机 · 联合回放")
args = parser.parse_args()
if args.output.resolve() == args.log.resolve():
    raise SystemExit("Use a separate SVG output")
with args.log.open() as stream:
    rows = list(csv.DictReader(stream))
m = f"m{args.motor}_"
if len(rows) < 2 or m + "current_A" not in rows[0]:
    raise SystemExit("Need a power log with the requested actuator and >=2 steps")
t = [float(row['time']) for row in rows]
duration = t[-1] - t[0]
if duration <= 0:
    raise SystemExit("Invalid duration")

ink, teal, amber, blue = "#17334a", "#00786a", "#bc4a16", "#365abd"
svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="940" height="855" viewBox="0 0 940 855">',
       '<rect width="940" height="855" fill="#f7f9fb" rx="16"/>',
       '<g font-family="Helvetica Neue, PingFang SC, sans-serif">']


def label(x, y, text, size=15, color=ink, anchor="start", bold=False):
    svg.append(f'<text x="{x}" y="{y}" fill="{color}" text-anchor="{anchor}" font-size="{size}" '
               f'font-weight="{600 if bold else 400}">{escape(text)}</text>')


def line(x, y, other_x, other_y, color="#d6e1e7"):
    svg.append(f'<path d="M{x:.1f} {y:.1f} L{other_x:.1f} {other_y:.1f}" stroke="{color}"/>')


def panel(idx, title, curves):
    top = 122 + 176 * idx
    label(32, top-20, title, 17, bold=True)
    series = []
    for n, (key, desc, color) in enumerate(curves):
        values = [float(row[key]) for row in rows]
        if key.endswith("_current_A"):
            values = list(map(abs, values))
        series.append((values, color))
        x = 900 - (len(curves)-n)*146
        line(x, top-27, x+20, top-27, color)
        label(x+26, top-22, desc, 15, color)
    lo = min(min(v) for v, _ in series)
    hi = max(max(v) for v, _ in series)
    step = 10**math.floor(math.log10(max(hi-lo, .01)/2))
    lo = math.floor(lo/step)*step
    hi = max(lo+step, math.ceil(hi/step)*step)

    def xy(i, v):
        return (94+800*(t[i]-t[0])/duration, top+114*(hi-v)/(hi-lo))

    for i in range(6):
        x = 94+160*i
        line(x, top, x, top+114)
        if idx == 3:
            label(x, top+138, f"{duration*i/5:.2f}", 14, anchor="middle")
    for v in (lo, (lo+hi)/2, hi):
        _, y = xy(0, v)
        line(94, y, 894, y)
        label(80, y+5, f"{v:.5g}", 14, anchor="end")
    if lo < 0 < hi:
        _, y = xy(0, 0)
        line(94, y, 894, y, "#8a9ca5")
    for values, color in series:
        # Retain min/max per bucket to keep current spikes visible.
        every = max(1, len(rows)//320)
        indices = {0, len(rows)-1}
        for start in range(0, len(rows), every):
            bucket = range(start, min(start+every, len(rows)))
            indices.update([min(bucket,key=values.__getitem__), max(bucket,key=values.__getitem__)])
        coords = [xy(i, values[i]) for i in sorted(indices)]
        points = " ".join(f"{x:.1f},{y:.1f}" for x, y in coords)
        svg.append(f'<polyline fill="none" stroke="{color}" stroke-width="2.3" '
                   f'stroke-linejoin="round" points="{points}"/>')


label(32, 42, args.title, 23, bold=True)
label(32, 70, f"执行器 {args.motor}   /   {duration:.2f} 秒    ·    负功率表示电池端回充", 15)
panel(0, "电池端功率  /  W", [("pack_W", "总功率", teal)])
panel(1, "电压  /  V", [("ocv_V", "开路电压", blue), ("bus_V", "母线电压", teal)])
panel(2, "温度  /  ℃", [(m+"winding_C", "绕组", amber), (m+"case_C", "壳体估计", teal)])
panel(3, "电机电流  /  A", [(m+"current_A", "电流绝对值", teal), (m+"limit_A", "可用上限", amber)])
label(494, 825, "经过时间  /  s", anchor="middle")
args.output.write_text("\n".join(svg + ["</g></svg>\n"]), encoding="utf-8")
