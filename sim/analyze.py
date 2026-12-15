"""Analyze a flight CSV (simulation or real): print scores and write report.html.

Usage: python analyze.py [input.csv] [report.html]      (standard library only)
"""
import html
import math
import os
import sys

import scoring as sc

CSS = """
body{margin:0;background:#f9f9f7}
.viz{--surface:#fcfcfb;--ink:#0b0b0b;--ink2:#52514e;--muted:#898781;--grid:#e1e0d9;--axis:#c3c2b7;--s1:#2a78d6;
 font-family:system-ui,-apple-system,"Segoe UI",sans-serif;color:var(--ink);background:var(--surface);
 max-width:640px;margin:24px auto;padding:20px 24px;border-radius:8px}
@media (prefers-color-scheme:dark){body{background:#0d0d0d}
 .viz{--surface:#1a1a19;--ink:#f0efec;--ink2:#c3c2b7;--grid:#2c2c2a;--axis:#383835;--s1:#3987e5}}
h1{font-size:20px;margin:0 0 4px}h2{font-size:15px;margin:24px 0 8px}
.sub,.note{color:var(--ink2);font-size:13px;line-height:1.6}
.legend{display:flex;gap:18px;margin:14px 0 4px;font-size:13px;color:var(--ink2)}
.sw{display:inline-block;width:18px;height:0;margin-right:6px;vertical-align:middle}
.sw.f{border-top:2px solid var(--s1)}.sw.p{border-top:1px solid var(--muted)}
.grid{stroke:var(--grid);stroke-width:1}.axis{stroke:var(--axis);stroke-width:1}
.tick{fill:var(--muted);font-size:11px}.atitle{fill:var(--ink2);font-size:12px}
.plan{fill:none;stroke:var(--muted);stroke-width:1}
.flown{fill:none;stroke:var(--s1);stroke-width:2;stroke-linejoin:round;stroke-linecap:round}
.node{fill:var(--muted);stroke:var(--surface);stroke-width:2}.hit{fill:rgba(0,0,0,0)}
.nlabel{fill:var(--ink2);font-size:12px}
table{border-collapse:collapse;width:100%;font-size:13px;font-variant-numeric:tabular-nums}
th,td{padding:6px 8px;text-align:right;border-bottom:1px solid var(--grid)}
th:first-child,td:first-child{text-align:left}th{color:var(--ink2);font-weight:600}
"""


def fmt(v, nd=3):
    return "-" if v is None else f"{v:.{nd}f}"


def svg_plot(rows, res):
    """Top-down view: horizontal axis = y (right), vertical axis = x (forward)."""
    vals = [c for r in rows for c in (r["x"], r["y"])] + [c for n in sc.NODES for c in n]
    lo, hi = min(vals) - 0.5, max(vals) + 0.5
    ML, MT, PW, MB, MR = 52, 16, 480, 40, 16
    k = PW / (hi - lo)
    X = lambda y: ML + (y - lo) * k
    Y = lambda x: MT + (hi - x) * k
    step = 1 if hi - lo <= 10 else 2
    ticks, t = [], math.ceil(lo / step) * step
    while t <= hi:
        ticks.append(t)
        t += step
    o = [f'<svg viewBox="0 0 {ML + PW + MR} {MT + PW + MB}" role="img" '
         f'aria-label="Top-down flight path" style="width:100%;height:auto">']
    for t in ticks:
        o.append(f'<line class="grid" x1="{X(t):.1f}" y1="{MT}" x2="{X(t):.1f}" y2="{MT + PW}"/>')
        o.append(f'<line class="grid" x1="{ML}" y1="{Y(t):.1f}" x2="{ML + PW}" y2="{Y(t):.1f}"/>')
        o.append(f'<text class="tick" x="{X(t):.1f}" y="{MT + PW + 16}" text-anchor="middle">{t:g}</text>')
        o.append(f'<text class="tick" x="{ML - 8}" y="{Y(t) + 4:.1f}" text-anchor="end">{t:g}</text>')
    o.append(f'<line class="axis" x1="{ML}" y1="{MT}" x2="{ML}" y2="{MT + PW}"/>')
    o.append(f'<line class="axis" x1="{ML}" y1="{MT + PW}" x2="{ML + PW}" y2="{MT + PW}"/>')
    o.append(f'<text class="atitle" x="{ML + PW / 2}" y="{MT + PW + 34}" text-anchor="middle">向右 y (m)</text>')
    o.append(f'<text class="atitle" transform="translate(14 {MT + PW / 2}) rotate(-90)" '
             f'text-anchor="middle">向前 x (m)</text>')
    plan = [sc.START] + sc.NODES
    o.append('<polyline class="plan" points="' + " ".join(f"{X(p[1]):.1f},{Y(p[0]):.1f}" for p in plan) + '"/>')
    o.append('<polyline class="flown" points="' +
             " ".join(f"{X(r['y']):.1f},{Y(r['x']):.1f}" for r in rows) + '"/>')
    for n in res["nodes"]:
        nx, ny = n["target"]
        tip = (f"节点 {n['index']}：水平 P95 {fmt(n['xy_p95'])} m，高度 P95 {fmt(n['h_p95'])} m"
               if n["valid"] else f"节点 {n['index']}：未完成停留")
        cx, cy = X(ny), Y(nx)
        o.append(f'<g><title>{html.escape(tip)}</title><circle class="hit" cx="{cx:.1f}" cy="{cy:.1f}" r="14"/>'
                 f'<circle class="node" cx="{cx:.1f}" cy="{cy:.1f}" r="5"/>'
                 f'<text class="nlabel" x="{cx + 9:.1f}" y="{cy - 9:.1f}">{n["index"]}</text></g>')
    o.append("</svg>")
    return "\n".join(o)


def build_html(csv_name, rows, res):
    score_rows = [("路径误差（RMS）", res["e_path"], sc.E0_PATH, res["score_path"], sc.W_PATH),
                  ("节点水平误差（各节点 P95 取最大）", res["e_xy"], sc.E0_XY, res["score_xy"], sc.W_XY),
                  ("节点高度误差（各节点 P95 取最大）", res["e_h"], sc.E0_H, res["score_h"], sc.W_H)]
    score_tr = "".join(f"<tr><td>{name}</td><td>{fmt(e)} m</td><td>{e0:.2f} m</td>"
                       f"<td>{sco:.2f} / {w}</td></tr>" for name, e, e0, sco, w in score_rows)
    score_tr += f'<tr><td><b>精度合计</b></td><td></td><td></td><td><b>{res["total"]:.2f} / 10</b></td></tr>'
    node_tr = "".join(
        f"<tr><td>{n['index']} ({n['target'][0]:g}, {n['target'][1]:g})</td>"
        + ("".join(f"<td>{fmt(n[k])}</td>" for k in ("xy_p95", "xy_mean", "xy_max", "h_p95", "h_mean", "h_max"))
           if n["valid"] else '<td colspan="6" style="text-align:center">未完成停留</td>')
        + "</tr>" for n in res["nodes"])
    return f"""<!doctype html>
<html lang="zh"><head><meta charset="utf-8"><title>飞行评分分析</title><style>{CSS}</style></head>
<body><div class="viz">
<h1>飞行评分分析</h1>
<p class="sub">数据文件 {html.escape(csv_name)}，共 {len(rows)} 行，按开题报告 7.3 到 7.4 节计算精度项（满分 10）。</p>
<div class="legend"><span><i class="sw f"></i>输入位置轨迹</span><span><i class="sw p"></i>计划正方形（圆点为节点）</span></div>
{svg_plot(rows, res)}
<h2>精度得分</h2>
<table><tr><th>项目</th><th>误差</th><th>满分阈值</th><th>得分</th></tr>{score_tr}</table>
<p class="note">路程完成度 c_L = {res['c_l']:.2f}，有效节点比例 c_N = {res['c_n']:.2f}。</p>
<h2>节点误差（每个节点停留的最后 1 秒，单位 m）</h2>
<table><tr><th>节点</th><th>水平 P95</th><th>水平均值</th><th>水平最大</th><th>高度 P95</th><th>高度均值</th><th>高度最大</th></tr>{node_tr}</table>
<p class="note">说明：此入口为诊断分析，未核验输入位置的来源。正式实机评分需要独立参考、标定与时间对齐记录（建议不确定度不超过 0.05 m），使用 assessment 工具。
边长、高度、阈值都是开题报告的初始讨论值，待教师确认。本报告只计算精度项，起降和任务完整性分项不在其中。</p>
</div></body></html>"""


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    csv_path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(here, "output.csv")
    out_path = sys.argv[2] if len(sys.argv) > 2 else os.path.join(here, "report.html")
    if not sc.self_check():
        print("self-check FAILED: scoring formulas disagree with hand values")
        return 2
    print("self-check OK")
    try:
        rows = sc.load(csv_path)
    except (OSError, KeyError, ValueError) as e:
        print(f"cannot read {csv_path}: {e!r}")
        return 1
    res = sc.evaluate(rows)
    print(f"path RMS error   : {fmt(res['e_path'])} m   score {res['score_path']:.2f}/{sc.W_PATH}")
    print(f"node xy P95 max  : {fmt(res['e_xy'])} m   score {res['score_xy']:.2f}/{sc.W_XY}")
    print(f"node height P95  : {fmt(res['e_h'])} m   score {res['score_h']:.2f}/{sc.W_H}")
    print(f"completion       : c_L={res['c_l']:.2f}  c_N={res['c_n']:.2f}")
    print(f"precision total  : {res['total']:.2f}/10")
    with open(out_path, "w", encoding="utf-8") as f:
        f.write(build_html(os.path.basename(csv_path), rows, res))
    print(f"report written   : {out_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
