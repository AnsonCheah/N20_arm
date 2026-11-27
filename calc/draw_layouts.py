"""Generate docs/layout_compare.html from calc/layout_compare.py (drawing = model)."""
import sys
sys.path.insert(0, __file__.rsplit("/", 1)[0])
from fold_layout import fold_section
from layout_compare import (geometry, loads, joints_for, floor, BIG, SMALL, GAP, D6, J6_C, COOL, G, TARGET)

S = 1.5          # px per mm
X0 = 70
Y = 150
PX = lambda mm: X0 + mm * S


def arm_svg(style, R, a2, h=250, label_x=True):
    parts, xw = geometry(style, R, a2)
    m = lambda v: v * 1000
    a2m, xwm, Rm = m(a2), m(xw), m(R)
    o = [f'<svg width="{int(PX(Rm)+80)}" viewBox="0 0 {int(PX(Rm)+80)} {h}" role="img" aria-label="{style} side view, to scale">',
         f'<rect width="100%" height="100%" fill="url(#grid)"/>']
    # base J1
    o.append(f'<rect x="{X0-42}" y="{Y+20}" width="84" height="{h-Y-28}" rx="6" class="b" opacity=".8"/>')
    o.append(f'<text x="{X0}" y="{Y+62}" class="in">J1</text>')
    o.append(f'<line x1="{X0-70}" y1="{h-8}" x2="{X0+70}" y2="{h-8}" class="ground"/>')
    big_r, sm_r = BIG["r"] * 1000 * S, SMALL["r"] * 1000 * S
    bigL, smL = BIG["L"] * 1000 * S, SMALL["L"] * 1000 * S
    raise_j6 = 0
    ticks = [("elbow", a2m)]
    # tubes
    o.append(f'<rect x="{X0}" y="{Y-12}" width="{a2m*S}" height="24" class="t"/>')
    o.append(f'<rect x="{PX(a2m)}" y="{Y-10}" width="{(xwm-a2m)*S}" height="20" class="t"/>')
    if style == "srs":
        x3 = m(BIG["r"] + GAP + BIG["L"] / 2)
        o.append(f'<rect x="{PX(x3)-bigL/2}" y="{Y-big_r}" width="{bigL}" height="{2*big_r}" rx="5" class="b"/>')
        o.append(f'<text x="{PX(x3)}" y="{Y+5}" class="in">J3 roll</text>')
        o.append(f'<circle cx="{PX(a2m)}" cy="{Y}" r="{big_r}" class="b"/><text x="{PX(a2m)}" y="{Y+5}" class="in">J4</text>')
        o.append(f'<circle cx="{PX(xwm)}" cy="{Y}" r="{sm_r}" class="s"/><text x="{PX(xwm)}" y="{Y+5}" class="in">J5</text>')
    elif style == "crx":
        x4 = m(BIG["r"] + GAP + SMALL["L"] / 2) + a2m
        o.append(f'<rect x="{PX(x4)-smL/2}" y="{Y-sm_r}" width="{smL}" height="{2*sm_r}" rx="5" class="s"/>')
        o.append(f'<text x="{PX(x4)}" y="{Y+5}" class="in">J4 roll</text>')
        o.append(f'<circle cx="{PX(a2m)}" cy="{Y}" r="{big_r}" class="b"/><text x="{PX(a2m)}" y="{Y+5}" class="in">J3</text>')
        o.append(f'<circle cx="{PX(xwm)}" cy="{Y}" r="{sm_r}" class="s"/><text x="{PX(xwm)}" y="{Y+5}" class="in">J5</text>')
        ticks.append(("J4", x4))
    else:
        raise_j6 = 55 * S   # J6 sits d5 ~ 55 mm above the forearm line in this pose
        o.append(f'<rect x="{PX(xwm)-sm_r}" y="{Y-raise_j6}" width="{2*sm_r}" height="{raise_j6+sm_r*0.2}" rx="5" class="s" opacity=".55"/>')
        o.append(f'<text x="{PX(xwm)}" y="{Y-raise_j6+sm_r+14}" class="in" font-size="11">J5</text>')
        o.append(f'<circle cx="{PX(a2m)}" cy="{Y}" r="{big_r}" class="b"/><text x="{PX(a2m)}" y="{Y+5}" class="in">J3</text>')
        o.append(f'<circle cx="{PX(xwm)}" cy="{Y}" r="{sm_r}" class="s"/><text x="{PX(xwm)}" y="{Y+5}" class="in">J4</text>')
    # J2 on top
    o.append(f'<circle cx="{X0}" cy="{Y}" r="{big_r}" class="b"/><text x="{X0}" y="{Y+5}" class="in">J2</text>')
    # J6 + flange + payload
    yj6 = Y - raise_j6
    x6a = PX(xwm + SMALL["r"] * 1000)
    o.append(f'<rect x="{x6a}" y="{yj6-sm_r}" width="{smL}" height="{2*sm_r}" rx="5" class="s"/>')
    o.append(f'<text x="{x6a+smL/2}" y="{yj6+5}" class="in">J6</text>')
    o.append(f'<rect x="{PX(Rm)-6}" y="{yj6-20}" width="6" height="40" class="ink"/>')
    o.append(f'<rect x="{PX(Rm)}" y="{yj6-18}" width="34" height="36" rx="3" class="p"/>')
    ticks += [("wrist", xwm), ("flange", Rm)]
    # dimension line
    o.append(f'<g class="dim"><line x1="{X0}" y1="22" x2="{PX(Rm)}" y2="22"/><line x1="{X0}" y1="15" x2="{X0}" y2="29"/>'
             f'<line x1="{PX(Rm)}" y1="15" x2="{PX(Rm)}" y2="29"/></g>')
    o.append(f'<text x="{(X0+PX(Rm))/2}" y="15" class="lbl">reach {Rm:.0f} mm (J1 / J2 axis → flange)</text>')
    if label_x:
        for name, x in ticks:
            o.append(f'<line x1="{PX(x)}" y1="{Y+40}" x2="{PX(x)}" y2="{Y+56}" class="dim" stroke-dasharray="3 3"/>')
            o.append(f'<text x="{PX(x)}" y="{Y+70}" class="lbl">{x:.0f}</text>')
    o.append('</svg>')
    return "\n".join(o)


def bar(style, R, a2):
    parts, _ = geometry(style, R, a2)
    full = 4.4
    segs = []
    for n, (mm, x) in parts.items():
        t = G * mm * x
        cls = "load" if n == "payload" else "tube" if "tube" in n else (
            "j4015" if (n in ("J3", "J3 (roll)") or (style == "srs" and n == "J4")) else "j2808")
        txt = f"{n.replace(' (roll)','')} {t:.2f}".replace("0.", ".") if t / full > .07 else ""
        segs.append(f'<div class="seg {cls}" style="width:{100*t/full:.2f}%" title="{n} {t:.2f} N·m">{txt}</div>')
    return "".join(segs)


R, a2 = 0.5, (0.5 - D6) / 2
rows = {}
for st in ("ur", "crx", "srs"):
    L = loads(st, R, a2)
    J = joints_for(st)
    rows[st] = dict(grav=L[2][0], need=L[2][1], margin=J[2].t_cont(COOL) / L[2][1],
                    j=[(k, J[k].motor.name, J[k].ratio, L[k][1], J[k].t_cont(COOL) / L[k][1]) for k in range(1, 7)])

names = {"ur": "UR style", "crx": "CRX style", "srs": "Upper-arm roll (6 joints)"}
seqs = {"ur": "J1 yaw · J2 pitch · J3 pitch (elbow) · J4 pitch · J5 yaw · J6 roll",
        "crx": "J1 yaw · J2 pitch · J3 pitch (elbow) · J4 forearm roll · J5 pitch · J6 roll",
        "srs": "J1 yaw · J2 pitch · J3 upper-arm roll · J4 pitch (elbow) · J5 pitch · J6 roll"}


def joint_table(st):
    r = []
    for k, mot, ratio, need, mg in rows[st]["j"]:
        cls = "bad" if mg < TARGET else ""
        r.append(f'<tr><td>J{k}</td><td>{mot}</td><td class="num">1:{ratio:.0f}</td><td class="num">{need:.2f}</td>'
                 f'<td class="num {cls}">{mg:.2f}×</td></tr>')
    return ("<table><thead><tr><th>Joint</th><th>Motor</th><th class='num'>Ratio</th><th class='num'>Need N·m</th>"
            "<th class='num'>Margin</th></tr></thead><tbody>" + "".join(r) + "</tbody></table>")


sheets = []
for st in ("ur", "crx", "srs"):
    d = rows[st]
    flag = "bad" if d["margin"] < TARGET else "good"
    sheets.append(f'''
  <section class="sheet">
    <div class="sheet-head"><h2>{names[st]}</h2><span class="tag">{seqs[st]}</span></div>
    <div class="draw">{arm_svg(st, R, a2)}</div>
    <div class="bar-wrap">
      <div class="bar-label"><span>J2 gravity load by part (full width = 4.4 N·m)</span>
        <span><strong>{d["grav"]:.2f} N·m</strong> · with acceleration {d["need"]:.2f} · <span class="{flag}">J2 margin {d["margin"]:.2f}×</span></span></div>
      <div class="bar">{bar(st, R, a2)}</div>
    </div>
    <details><summary>All joints</summary><div class="tablebox">{joint_table(st)}</div></details>
  </section>''')

floors = []
for st in ("ur", "crx", "srs"):
    a, f, r = floor(st)
    floors.append((st, a, f, r))
floor_rows = "".join(f'<tr><td>{names[s]}</td><td class="num">{a*1000:.0f}</td><td class="num">{f*1000:.0f}</td>'
                     f'<td class="num">{D6*1000:.0f}</td><td class="num"><strong>{r*1000:.0f}</strong></td></tr>'
                     for s, a, f, r in floors)
floor_svgs = "".join(f'<div class="mini"><div class="mini-h">{names[s]} · {r*1000:.0f} mm</div><div class="draw">{arm_svg(s, r, a, h=230, label_x=False)}</div></div>'
                     for s, a, f, r in floors)

ur, crx, srs = rows["ur"], rows["crx"], rows["srs"]
html = open(__file__.rsplit("/", 1)[0] + "/layout_template.html").read()
html = (html.replace("{{FOLD}}", fold_section()).replace("{{SHEETS}}", "".join(sheets)).replace("{{FLOOR_ROWS}}", floor_rows)
        .replace("{{FLOOR_SVGS}}", floor_svgs)
        .replace("{{UR_G}}", f"{ur['grav']:.2f}").replace("{{CRX_G}}", f"{crx['grav']:.2f}").replace("{{SRS_G}}", f"{srs['grav']:.2f}")
        .replace("{{UR_M}}", f"{ur['margin']:.2f}").replace("{{CRX_M}}", f"{crx['margin']:.2f}").replace("{{SRS_M}}", f"{srs['margin']:.2f}")
        .replace("{{A2}}", f"{a2*1000:.0f}").replace("{{XW}}", f"{(R-D6)*1000:.0f}").replace("{{D6}}", f"{D6*1000:.0f}"))
out = sys.argv[1] if len(sys.argv) > 1 else "docs/layout_compare.html"
open(out, "w").write(html)
print("wrote", out)
