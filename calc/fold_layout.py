"""UR and CRX layouts from the user's fold drafts, with swing-under and flat-fold rules.

Fold view (front, arm folded flat): z up along the upper arm, y to the side.
  J1 (yaw) at y = 0, 4015 module Ø56 standing up. J2 is beside J1 (to -y); J2 axis meets the J1 axis.
  Upper arm goes up from J2 to J3 (same side band as J2).
  Forearm is on the other side of J3, in the band over J1, so it can swing past the upper arm
  ("swing underneath") and fold flat next to it.
Rule: when the forearm points straight down (flat fold, or passing under during a swing), every module
  in the J1 band must stay CLEAR mm above the J1 top. Modules beside J1 must stay CLEAR above the table.

Coordinates below: s = distance from the J3 axis along the forearm (down in the fold view).
Reach = largest distance from the J1 axis to tool0 with the arm horizontal.
Run: python3 calc/fold_layout.py
"""
import math
import sys
sys.path.insert(0, __file__.rsplit("/", 1)[0])
from torque_budget import M4015, M2808, Joint, G, LINK_KG_PER_M, PAYLOAD, ALPHA, TARGET  # noqa: E402

COOL = "open_al"
CLEAR = 0.010          # m, clearance to J1 / table when the forearm hangs down
GAP = 0.004            # m, between neighbouring modules
BASE = 0.015           # m, base plate under J1
R_B, L_B, M_B = 0.028, 0.075, 0.275     # 4015 module
R_S, L_S, M_S = 0.022, 0.061, 0.145     # 2808 module
FLANGE = 0.005
J1_TOP = R_B           # J1 top above the J2 axis (J2 top level = J1 top, per the draft)
J1_BAND = R_B          # J1 occupies |y| <= 28 mm


def big(r): return Joint(M4015, r, M_B - M4015.mass)
def small(r): return Joint(M2808, r, M_S - M2808.mass)


def ur(a2):
    """UR draft: J4 (pitch) at forearm end over J1, J5 (along forearm) beside it, J6 (pitch) under J5."""
    y4 = (-R_B, -R_B + L_S)                     # J4 band, starts at the J3 output face
    y5 = (y4[1] + GAP, y4[1] + GAP + 2 * R_S)   # J5 band (beside J1)
    y5c = sum(y5) / 2
    d5 = -R_S + L_S + GAP + R_S                 # J4 axis -> J6 axis, along J5 axis (65 mm)
    d6 = -R_S + L_S + FLANGE                    # J5 axis -> tool0, along J6 axis (44 mm)
    # largest forearm (J3 -> J4 axis) allowed by the fold rule:
    #   J4 (in the J1 band) bottom: s4 + R_S <= a2 - J1_TOP - CLEAR
    #   J6 (beside J1) bottom:      s4 + d5 + R_S <= a2 + (L_B - R_B) + BASE - CLEAR
    s4_max = min(a2 - J1_TOP - CLEAR - R_S, a2 + (L_B - R_B) + BASE - CLEAR - d5 - R_S)
    ext = math.hypot(d5, d6)                    # J4 axis -> tool0, wrist laid out for reach
    lat = y5c
    # positions (along the arm from J4 axis) in the max-reach pose
    c, s = d5 / ext, d6 / ext
    j5_c = (-R_S + L_S / 2) * c
    j6_c = d5 * c + (y5c - y5c + (-R_S + L_S / 2)) * s   # J6 centre is 8.5 mm along its axis from J5 axis
    return dict(s_max=s4_max, ext=ext, lat=lat, d5=d5, d6=d6, j5=j5_c, j6=j6_c, elbow_mod=None)


def crx(a2):
    """CRX draft: J4 roll beside J3 at the elbow, forearm, J5 (pitch) at the end, J6 roll beside J5."""
    yf = -R_B + R_S                              # forearm / J4 axis (y)
    y5 = (-R_B + 0.009, -R_B + 0.009 + L_S)      # J5 band: forearm attaches near its back end
    y6c = y5[1] + GAP + R_S                      # J6 axis (y)
    d6 = -R_S + L_S + FLANGE                     # J5 axis -> tool0 along J6 axis (44 mm)
    # J5 is in the J1 band: s5 + R_S <= a2 - J1_TOP - CLEAR
    # J6 is beside J1:      s5 - R_S + L_S <= a2 + (L_B - R_B) + BASE - CLEAR
    s5_max = min(a2 - J1_TOP - CLEAR - R_S, a2 + (L_B - R_B) + BASE - CLEAR - (L_S - R_S))
    return dict(s_max=s5_max, ext=d6, lat=y6c, yf=yf, j5_off=sum(y5) / 2 - yf, j6_off=y6c - yf, d6=d6,
                j4_s=-R_B + L_S / 2)


def solve_a2(style, R=0.500):
    """Smallest upper arm that reaches R with the longest forearm the fold rule allows."""
    lo, hi = 0.05, 0.6
    for _ in range(60):
        a2 = (lo + hi) / 2
        g = ur(a2) if style == "ur" else crx(a2)
        reach = math.hypot(a2 + g["s_max"] + g["ext"], g["lat"])
        lo, hi = (lo, a2) if reach >= R else (a2, hi)
    return hi


def model(style, a2, s):
    """Point masses (kg, x along the arm from J2) in the max-reach pose, and joint loads."""
    t = LINK_KG_PER_M
    if style == "ur":
        g = ur(a2)
        x4 = a2 + s
        parts = {"upper tube": (t * a2, a2 / 2), "J3": (M_B, a2), "forearm tube": (t * s, a2 + s / 2),
                 "J4": (M_S, x4), "J5": (M_S, x4 + g["j5"]), "J6": (M_S, x4 + g["j6"]),
                 "payload": (PAYLOAD, x4 + g["ext"])}
        tail4 = [(M_S, g["j5"]), (M_S, g["j6"]), (PAYLOAD, g["ext"])]
        tail5 = [(M_S, -R_S + L_S / 2), (PAYLOAD, g["d6"])]
        reach = math.hypot(x4 + g["ext"], g["lat"])
        j = {1: big(20), 2: big(30), 3: big(25), 4: small(25), 5: small(25), 6: small(15)}
    else:
        g = crx(a2)
        x5 = a2 + s
        parts = {"upper tube": (t * a2, a2 / 2), "J3": (M_B, a2), "J4": (M_S, a2 + g["j4_s"]),
                 "forearm tube": (t * (s - (-R_B + L_S)), a2 + (s + (-R_B + L_S)) / 2),
                 "J5": (M_S, x5), "J6": (M_S, x5 + (-R_S + L_S / 2)), "payload": (PAYLOAD, x5 + g["d6"])}
        tail5 = [(M_S, -R_S + L_S / 2), (PAYLOAD, g["d6"])]
        # forearm roll: side offsets of J5, J6, payload + bent-wrist lever
        tail4 = [(M_S, g["j5_off"]), (M_S, g["j6_off"]), (PAYLOAD, g["j6_off"])] + tail5
        reach = math.hypot(x5 + g["d6"], g["lat"])
        j = {1: big(20), 2: big(30), 3: big(25), 4: small(30), 5: small(25), 6: small(15)}

    def about(x0, pts):
        return (G * sum(m * (x - x0) for m, x in pts if x > x0), sum(m * (x - x0) ** 2 for m, x in pts if x > x0))

    pts = list(parts.values())
    tg = lambda p: (G * sum(m * x for m, x in p), sum(m * x * x for m, x in p))
    L = {1: (0.0, about(0, pts)[1]), 2: about(0, pts), 3: about(a2, pts), 4: tg(tail4), 5: tg(tail5),
         6: (G * PAYLOAD * 0.02, PAYLOAD * 0.02 ** 2)}
    L = {k: (gr, gr + i * ALPHA) for k, (gr, i) in L.items()}
    return parts, L, j, reach


if __name__ == "__main__":
    print(f"Clearance {CLEAR*1000:.0f} mm, module gaps {GAP*1000:.0f} mm, cooling {COOL}, payload {PAYLOAD*1000:.0f} g\n")
    for style in ("ur", "crx"):
        a2 = solve_a2(style)
        g = ur(a2) if style == "ur" else crx(a2)
        s = g["s_max"]
        parts, L, j, reach = model(style, a2, s)
        name = "UR draft" if style == "ur" else "CRX draft"
        print(f"=== {name}: upper arm (J2->J3) {a2*1000:.0f} mm, J3 -> {'J4' if style=='ur' else 'J5'} axis "
              f"{s*1000:.0f} mm, wrist extension {g['ext']*1000:.0f} mm, side offset of tool0 {g['lat']*1000:.0f} mm, "
              f"reach {reach*1000:.0f} mm")
        print("  J2 load by part: " + ", ".join(f"{n} {G*m*x:.2f}" for n, (m, x) in parts.items()))
        for k in range(1, 7):
            gr, need = L[k]
            cont = j[k].t_cont(COOL)
            print(f"  J{k} {j[k].motor.name} 1:{j[k].ratio:<3.0f} grav {gr:5.2f}  need {need:5.2f}  cont {cont:5.2f}  "
                  f"margin {cont/need:5.2f}x")
        print()


def fold_svg(style):
    """Front view of the flat-folded arm, to scale (mm), as an SVG string."""
    a2 = solve_a2(style)
    g = ur(a2) if style == "ur" else crx(a2)
    s = g["s_max"]
    k = 1000
    R = []   # (y0, y1, z0, z1, cls, label)
    R.append((-36, 36, -(L_B - R_B) * k - BASE * k, -(L_B - R_B) * k, "base", ""))
    R.append((-28, 28, -(L_B - R_B) * k, R_B * k, "b", "1"))
    R.append((-107, -32, -28, 28, "b", "2"))
    R.append((-84, -54, 28, a2 * k - 28, "t", ""))
    R.append((-107, -32, a2 * k - 28, a2 * k + 28, "b", "3"))
    zt = a2 * k - s * k     # wrist axis height
    if style == "ur":
        R.append((-28, -4, zt, a2 * k, "t", ""))
        R.append((-28, 33, zt - 22, zt + 22, "s", "4"))
        R.append((37, 81, zt - 39, zt + 22, "s", "5"))
        R.append((37, 98, zt - 65 - 22, zt - 65 + 22, "s", "6"))
        R.append((98, 103, zt - 65 - 16, zt - 65 + 16, "f", ""))
    else:
        R.append((-18, 6, zt, a2 * k - 33, "t", ""))
        R.append((-28, 16, a2 * k - 33, a2 * k + 28, "s", "4"))
        R.append((-19, 42, zt - 22, zt + 22, "s", "5"))
        R.append((46, 90, zt - 39, zt + 22, "s", "6"))
        R.append((52, 84, zt - 44, zt - 39, "f", ""))
    ymin, ymax = -120, 120
    zmin, zmax = -(L_B - R_B) * k - BASE * k - 10, a2 * k + 45
    sc = 1.2
    W, H = (ymax - ymin) * sc, (zmax - zmin) * sc
    X = lambda y: (y - ymin) * sc
    Z = lambda z: (zmax - z) * sc
    o = [f'<svg width="{W:.0f}" viewBox="0 0 {W:.0f} {H:.0f}" role="img" aria-label="{style} draft folded flat, to scale">',
         '<rect width="100%" height="100%" fill="url(#grid)"/>']
    for y0, y1, z0, z1, cls, lab in R:
        cl = {"b": "b", "s": "s", "t": "t", "f": "ink", "base": "t"}[cls]
        o.append(f'<rect x="{X(y0):.1f}" y="{Z(z1):.1f}" width="{(y1-y0)*sc:.1f}" height="{(z1-z0)*sc:.1f}" class="{cl}" rx="2"/>')
        if lab:
            o.append(f'<text x="{X((y0+y1)/2):.1f}" y="{Z((z0+z1)/2)+5:.1f}" class="in">J{lab}</text>')
    jt = R_B * k
    o.append(f'<line x1="{X(-28):.1f}" y1="{Z(jt+CLEAR*k):.1f}" x2="{X(28):.1f}" y2="{Z(jt+CLEAR*k):.1f}" class="dim" stroke-dasharray="3 3"/>')
    o.append(f'<text x="{X(-30):.1f}" y="{Z(jt+CLEAR*k)+4:.1f}" class="lbl" text-anchor="end" style="text-anchor:end">10 mm clear</text>')
    o.append(f'<line x1="{X(-115):.1f}" y1="{Z(0):.1f}" x2="{X(-110):.1f}" y2="{Z(0):.1f}" class="dim"/>')
    o.append(f'<line x1="{X(-112):.1f}" y1="{Z(0):.1f}" x2="{X(-112):.1f}" y2="{Z(a2*k):.1f}" class="dim"/>')
    o.append(f'<text x="{X(-117):.1f}" y="{Z(a2*k/2):.1f}" class="lbl" transform="rotate(-90 {X(-117):.1f} {Z(a2*k/2):.1f})">upper arm {a2*k:.0f}</text>')
    o.append(f'<line x1="{X(110):.1f}" y1="{Z(a2*k):.1f}" x2="{X(110):.1f}" y2="{Z(zt):.1f}" class="dim"/>')
    o.append(f'<text x="{X(117):.1f}" y="{Z((a2*k+zt)/2):.1f}" class="lbl" transform="rotate(90 {X(117):.1f} {Z((a2*k+zt)/2):.1f})">forearm {s*k:.0f}</text>')
    o.append('</svg>')
    return "\n".join(o), a2, s


def fold_section():
    cards, rows = [], []
    for style, name in (("ur", "UR draft"), ("crx", "CRX draft")):
        svg, a2, s = fold_svg(style)
        parts, L, j, reach = model(style, a2, s)
        need2 = L[2][1]
        m2 = j[2].t_cont(COOL) / need2
        r_need = math.ceil(j[2].ratio * TARGET / m2)
        h = (a2 + R_B + (L_B - R_B) + BASE) * 1000
        cards.append(f'<div class="mini"><div class="mini-h">{name} · folded flat · height {h:.0f} mm</div>'
                     f'<div class="draw">{svg}</div></div>')
        rows.append((name, a2, s, reach, L[2][0], need2, m2, r_need, L[3][1], L[4][1]))
    tr = "".join(f'<tr><td>{n}</td><td class="num">{a*1000:.0f}</td><td class="num">{s*1000:.0f}</td>'
                 f'<td class="num">{r*1000:.0f}</td><td class="num">{g:.2f}</td><td class="num">{nd:.2f}</td>'
                 f'<td class="num {"bad" if m < TARGET else "good"}">{m:.2f}×</td><td class="num">1:{rq}</td>'
                 f'<td class="num">{n3:.2f}</td><td class="num">{n4:.2f}</td></tr>'
                 for n, a, s, r, g, nd, m, rq, n3, n4 in rows)
    return f'''
  <section class="sheet">
    <div class="sheet-head"><h2>Your drafts with swing-under and flat fold</h2><span class="tag">calc/fold_layout.py</span></div>
    <p>Rule: the forearm sits in the band above J1, beside the upper arm. When it hangs straight down (flat fold, or passing under the upper arm in a swing), each module above J1 stays 10 mm clear of the J1 top. Modules beside J1 stay 10 mm clear of the table. The forearm is made as long as this rule allows, and the upper arm is made just long enough for 500 mm reach.</p>
    <div class="fold-row">{"".join(cards)}</div>
    <div class="tablebox"><table>
      <thead><tr><th>Draft</th><th class="num">Upper arm</th><th class="num">Forearm</th><th class="num">Reach</th><th class="num">J2 grav</th><th class="num">J2 need</th><th class="num">J2 margin at 1:30</th><th class="num">J2 ratio for 1.5×</th><th class="num">J3 need</th><th class="num">J4 need</th></tr></thead>
      <tbody>{tr}</tbody></table></div>
    <p class="note">Lengths in mm, torque in N·m. Forearm = J3 axis to the last pitch axis (UR: J4, CRX: J5).</p>
  </section>'''
