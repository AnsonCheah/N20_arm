"""Symmetric in-line arm with a dogleg elbow, compared with the CRX fold draft.

In-line layout (all links in one center plane, J1 axis in that plane):
  J1 yaw (column) | J2 pitch on top of J1 | upper arm with dogleg | J3 pitch (elbow)
  | J4 forearm roll next to the elbow | forearm | J5 pitch | J6 roll in line | tool0
  J4, J5 and J6 axes meet at one point (spherical wrist).
  The dogleg puts the elbow axis DOGLEG mm off the upper-arm line, so the forearm can fold back
  flat over the upper arm in the same plane.

CRX fold draft: from calc/fold_layout.py (forearm beside the upper arm, swing-under, flat fold).
Both use the slim joint modules (calc/gearbox_drawing.py): 4015 Ø46 x 76, 2808 Ø36 x 65.
Run: python3 calc/inline_layout.py [out.html]
"""
import math
import sys
sys.path.insert(0, __file__.rsplit("/", 1)[0])
import fold_layout as F                                                    # noqa: E402
from torque_budget import M4015, M2808, Joint, G, LINK_KG_PER_M, PAYLOAD, ALPHA, TARGET  # noqa: E402

# slim module sizes (m, kg)
RB, LB, MB = 0.023, 0.076, 0.275
RS, LS, MS = 0.018, 0.065, 0.145
GAP, FLANGE = 0.004, 0.005
DOGLEG = 0.042            # elbow axis offset from the upper-arm line (beam r 15 + J4 r 18 + 9 gap)
BEAM_R = 0.015            # upper arm / forearm tube radius
COOL = "open_al"
R = 0.500

# apply slim sizes to the CRX fold model too
F.R_B, F.L_B, F.M_B = RB, LB, MB
F.R_S, F.L_S, F.M_S = RS, LS, MS
F.J1_TOP = F.J1_BAND = RB


def big(r): return Joint(M4015, r, MB - M4015.mass)
def small(r): return Joint(M2808, r, MS - M2808.mass)


D6 = RS + LS + FLANGE                 # J5 axis -> tool0 with J6 in line (0.088 m)
J4_C = RB + GAP + LS / 2              # J4 centre after the elbow axis
J6_C = RS + LS / 2                    # J6 centre after the J5 axis


def inline(a2, R=R):
    xw = R - D6
    a3 = xw - a2
    beam2 = math.hypot(a2, DOGLEG) + 0.02          # dogleg makes the upper-arm beam a little longer
    fore_start = a2 + RB + GAP + LS                # forearm tube starts after J4
    parts = {"upper tube": (LINK_KG_PER_M * beam2, a2 / 2), "J3": (MB, a2), "J4": (MS, a2 + J4_C),
             "forearm tube": (LINK_KG_PER_M * (xw - fore_start), (fore_start + xw) / 2),
             "J5": (MS, xw), "J6": (MS, xw + J6_C), "payload": (PAYLOAD, R)}
    tail = [(MS, J6_C), (PAYLOAD, D6)]
    j = {1: big(20), 2: big(30), 3: big(25), 4: small(25), 5: small(25), 6: small(15)}
    return parts, tail, j, a3


def loads(parts, a2, tail4, tail5):
    pts = list(parts.values())
    about = lambda x0: (G * sum(m * (x - x0) for m, x in pts if x > x0), sum(m * (x - x0) ** 2 for m, x in pts if x > x0))
    tg = lambda p: (G * sum(m * x for m, x in p), sum(m * x * x for m, x in p))
    L = {1: (0.0, about(0)[1]), 2: about(0), 3: about(a2), 4: tg(tail4), 5: tg(tail5), 6: (G * PAYLOAD * 0.02, PAYLOAD * 4e-4)}
    return {k: (g, g + i * ALPHA) for k, (g, i) in L.items()}


def floor_inline():
    a2 = RB + GAP + RB
    fore = RB + GAP + LS + GAP + RS
    return a2, fore, a2 + fore + D6


def floor_crx():
    s5 = (-RB + LS) + GAP + RS                  # J4 sits beside J3; J5 right after J4
    a2 = s5 + F.J1_TOP + F.CLEAR + RS           # fold rule: forearm <= upper arm - (J1 top + clear + J5 r)
    g = F.crx(a2)
    return a2, s5, math.hypot(a2 + s5 + g["ext"], g["lat"])


def summary():
    rows = {}
    # in-line: elbow in the middle of J2 -> wrist
    a2 = (R - D6) / 2
    parts, tail, j, a3 = inline(a2)
    L = loads(parts, a2, tail, tail)
    rows["inline"] = dict(a2=a2, fore=a3, parts=parts, L=L, j=j, mass=sum(m for m, _ in parts.values()) - PAYLOAD)
    # CRX fold draft
    a2c = F.solve_a2("crx")
    g = F.crx(a2c)
    pc, Lc, jc, reach = F.model("crx", a2c, g["s_max"])
    rows["crx"] = dict(a2=a2c, fore=g["s_max"], parts=pc, L=Lc, j=jc, mass=sum(m for m, _ in pc.values()) - PAYLOAD)
    for r in rows.values():
        r["margin"] = {k: r["j"][k].t_cont(COOL) / r["L"][k][1] for k in range(1, 7)}
        r["ratio15"] = math.ceil(30 * TARGET / r["margin"][2])
    return rows


# ------------------------------------------------------------------ drawing (side view, arm straight out)
S, X0, Y0 = 1.3, 70, 120


def side_svg(style, rows):
    r = rows[style]
    a2, fore = r["a2"] * 1000, r["fore"] * 1000
    P = lambda x: X0 + x * S
    o = [f'<svg width="{int(P(R*1000)+70)}" viewBox="0 0 {int(P(R*1000)+70)} 230" role="img" aria-label="{style} side view">',
         '<rect width="100%" height="100%" fill="url(#grid)"/>',
         f'<rect x="{X0-RB*1000*S}" y="{Y0+20}" width="{2*RB*1000*S}" height="80" class="b" opacity=".8"/>',
         f'<line x1="{X0-50}" y1="{Y0+100}" x2="{X0+50}" y2="{Y0+100}" class="ground"/>']
    rb, rs, lb, ls = RB * 1000 * S, RS * 1000 * S, LB * 1000 * S, LS * 1000 * S
    if style == "inline":
        # dogleg geometry in the fold frame: beam straight up from J2, bends near the elbow,
        # elbow axis DOGLEG to the side of the beam line. Rotate so J2 -> J3 is horizontal.
        h = DOGLEG * 1000
        a2v = math.sqrt(a2 ** 2 - h ** 2)
        ux, uz = h / a2, a2v / a2
        rot = lambda xf, zf: (xf * ux + zf * uz, -(zf * ux - xf * uz))
        kx, ky = rot(0, a2v - 45)
        o.append(f'<polyline points="{X0},{Y0} {P(kx)},{Y0 + ky*S} {P(a2)},{Y0}" class="tube" fill="none" stroke-width="{2*BEAM_R*1000*S}"/>')
        x4 = a2 + J4_C * 1000
        xw = a2 + fore
        o.append(f'<rect x="{P(x4)-ls/2}" y="{Y0-rs}" width="{ls}" height="{2*rs}" rx="4" class="s"/><text x="{P(x4)}" y="{Y0+5}" class="in">J4</text>')
        o.append(f'<rect x="{P(x4)+ls/2}" y="{Y0-BEAM_R*1000*S}" width="{P(xw)-P(x4)-ls/2}" height="{2*BEAM_R*1000*S}" class="t"/>')
        o.append(f'<circle cx="{P(a2)}" cy="{Y0}" r="{rb}" class="b"/><text x="{P(a2)}" y="{Y0+5}" class="in">J3</text>')
        o.append(f'<circle cx="{P(xw)}" cy="{Y0}" r="{rs}" class="s"/><text x="{P(xw)}" y="{Y0+5}" class="in">J5</text>')
        x6 = xw + RS * 1000
        o.append(f'<rect x="{P(x6)}" y="{Y0-rs}" width="{ls}" height="{2*rs}" rx="4" class="s"/><text x="{P(x6)+ls/2}" y="{Y0+5}" class="in">J6</text>')
        o.append(f'<rect x="{P(R*1000)-5}" y="{Y0-16}" width="5" height="32" class="ink"/><rect x="{P(R*1000)}" y="{Y0-15}" width="28" height="30" rx="3" class="p"/>')
        o.append(f'<text x="{P(kx)}" y="{Y0 + min(ky, 0)*S - 18}" class="lbl">dogleg: elbow {DOGLEG*1000:.0f} mm off the beam line</text>')
    else:
        g = F.crx(r["a2"])
        o.append(f'<rect x="{X0}" y="{Y0-BEAM_R*1000*S}" width="{a2*S}" height="{2*BEAM_R*1000*S}" class="t"/>')
        x4 = a2 + g["j4_s"] * 1000
        xw = a2 + fore
        o.append(f'<rect x="{P(x4)}" y="{Y0-BEAM_R*1000*S*0.8}" width="{P(xw)-P(x4)}" height="{2*BEAM_R*1000*S*0.8}" class="t"/>')
        o.append(f'<rect x="{P(x4)-rs}" y="{Y0-ls/2}" width="{2*rs}" height="{ls}" rx="4" class="s" opacity=".55"/>')
        o.append(f'<circle cx="{P(a2)}" cy="{Y0}" r="{rb}" class="b"/><text x="{P(a2)}" y="{Y0+5}" class="in">J3</text>')
        o.append(f'<text x="{P(x4)+rs+4}" y="{Y0-ls/2+10}" class="lbl" style="text-anchor:start">J4 (beside J3)</text>')
        o.append(f'<circle cx="{P(xw)}" cy="{Y0}" r="{rs}" class="s"/><text x="{P(xw)}" y="{Y0+5}" class="in">J5</text>')
        o.append(f'<rect x="{P(xw)-rs}" y="{Y0-rs}" width="{(g["d6"]*1000+RS*1000)*S}" height="{2*rs}" rx="4" class="s" opacity=".55"/>')
        o.append(f'<text x="{P(xw)+12}" y="{Y0-rs-6}" class="lbl" style="text-anchor:start">J6 beside J5</text>')
        o.append(f'<rect x="{P(xw + g["d6"]*1000)-5}" y="{Y0-16}" width="5" height="32" class="ink"/>')
        o.append(f'<rect x="{P(xw + g["d6"]*1000)}" y="{Y0-15}" width="28" height="30" rx="3" class="p"/>')
    o.append(f'<circle cx="{X0}" cy="{Y0}" r="{rb}" class="b"/><text x="{X0}" y="{Y0+5}" class="in">J2</text>')
    o.append(f'<g class="dim"><line x1="{X0}" y1="26" x2="{P(R*1000)}" y2="26"/><line x1="{X0}" y1="20" x2="{X0}" y2="32"/><line x1="{P(R*1000)}" y1="20" x2="{P(R*1000)}" y2="32"/></g>')
    o.append(f'<text x="{(X0+P(R*1000))/2}" y="18" class="lbl">reach 500 mm to tool0 (J2 / J1 axis → flange)</text>')
    for nm, x in (("elbow", a2), ("wrist", a2 + fore)):
        o.append(f'<line x1="{P(x)}" y1="{Y0+50}" x2="{P(x)}" y2="{Y0+62}" class="dim"/><text x="{P(x)}" y="{Y0+76}" class="lbl">{x:.0f}</text>')
    o.append('</svg>')
    return "\n".join(o)


def fold_inline_svg(rows):
    """In-line arm folded flat: beam straight up from J2, bends near the elbow so the elbow axis is
    DOGLEG to the side; the forearm then runs straight back down beside the beam."""
    r = rows["inline"]
    a2, fore = r["a2"] * 1000, r["fore"] * 1000
    h = DOGLEG * 1000
    a2v = math.sqrt(a2 ** 2 - h ** 2)
    W, H = 240, a2v + 170
    cx = 90
    Z = lambda z: H - 88 - z
    bw = 2 * BEAM_R * 1000
    fx = cx + h
    o = [f'<svg width="{W}" viewBox="0 0 {W} {H:.0f}" role="img" aria-label="in-line arm folded">',
         '<rect width="100%" height="100%" fill="url(#grid)"/>',
         f'<rect x="{cx-RB*1000}" y="{Z(0)+RB*1000}" width="{2*RB*1000}" height="30" class="b" opacity=".8"/>',
         f'<polyline points="{cx},{Z(0)} {cx},{Z(a2v-45)} {fx},{Z(a2v)}" fill="none" class="tube" stroke-width="{bw}"/>']
    j4 = a2v - J4_C * 1000
    zw = a2v - fore
    o.append(f'<rect x="{fx-bw/2}" y="{Z(j4-LS*500)}" width="{bw}" height="{(j4-LS*500-zw)}" class="t"/>')
    o.append(f'<rect x="{fx-RS*1000}" y="{Z(j4+LS*500)}" width="{2*RS*1000}" height="{LS*1000}" rx="4" class="s"/><text x="{fx}" y="{Z(j4)+4}" class="in">J4</text>')
    o.append(f'<circle cx="{cx}" cy="{Z(0)}" r="{RB*1000}" class="b"/><text x="{cx}" y="{Z(0)+4}" class="in">J2</text>')
    o.append(f'<circle cx="{fx}" cy="{Z(a2v)}" r="{RB*1000}" class="b"/><text x="{fx}" y="{Z(a2v)+4}" class="in">J3</text>')
    o.append(f'<rect x="{fx+RS*1000}" y="{Z(zw)-RS*1000}" width="{LS*1000}" height="{2*RS*1000}" rx="4" class="s"/><text x="{fx+RS*1000+LS*500}" y="{Z(zw)+4}" class="in">J6</text>')
    o.append(f'<circle cx="{fx}" cy="{Z(zw)}" r="{RS*1000}" class="s" stroke="var(--sheet)" stroke-width="1.5"/><text x="{fx}" y="{Z(zw)+4}" class="in">J5</text>')
    gap = math.hypot(h, zw) - (RB + RS) * 1000
    o.append(f'<text x="{W/2}" y="{H-24}" class="lbl">elbow folded 180°, J5 at 90°</text>')
    o.append(f'<text x="{W/2}" y="{H-10}" class="lbl">J5 to J2 gap {gap:.1f} mm</text>')
    o.append('</svg>')
    return "\n".join(o)


def table(rows):
    def mrow(name, f):
        return f"<tr><td>{name}</td><td class='num'>{f(rows['inline'])}</td><td class='num'>{f(rows['crx'])}</td></tr>"
    fi, fc = floor_inline(), floor_crx()
    out = [
        mrow("Upper arm (J2 → J3 axis)", lambda r: f"{r['a2']*1000:.0f} mm"),
        mrow("Forearm (J3 → J5 axis)", lambda r: f"{r['fore']*1000:.0f} mm"),
        mrow("Moving mass after J2", lambda r: f"{r['mass']:.2f} kg"),
        mrow("J2 gravity / with acceleration", lambda r: f"{r['L'][2][0]:.2f} / {r['L'][2][1]:.2f} N·m"),
        mrow("J2 margin at 1:30", lambda r: f"<span class='{'good' if r['margin'][2] >= TARGET else 'bad'}'>{r['margin'][2]:.2f}×</span>"),
        mrow("J2 ratio for 1.5×", lambda r: f"1:{r['ratio15']}"),
        mrow("J3 need / margin", lambda r: f"{r['L'][3][1]:.2f} N·m / {r['margin'][3]:.1f}×"),
        mrow("J4 need / margin", lambda r: f"{r['L'][4][1]:.2f} N·m / {r['margin'][4]:.1f}×"),
        f"<tr><td>J4 ratio</td><td class='num'>1:25</td><td class='num'>1:30</td></tr>",
        f"<tr><td>Reach floor (modules nearly touch)</td><td class='num'>{fi[2]*1000:.0f} mm</td><td class='num'>{fc[2]*1000:.0f} mm</td></tr>",
        "<tr><td>Forearm swings under the upper arm</td><td class='num bad'>No</td><td class='num good'>Yes</td></tr>",
        "<tr><td>Flat fold</td><td class='num'>Yes, in the arm plane (dogleg)</td><td class='num'>Yes, side by side</td></tr>",
        "<tr><td>Wrist</td><td class='num'>Spherical (J4, J5, J6 meet)</td><td class='num'>Offset (J6 beside J5)</td></tr>",
        "<tr><td>Inverse kinematics</td><td class='num'>Closed form, simple</td><td class='num'>Geometric, more complex</td></tr>",
        "<tr><td>Width (side to side)</td><td class='num'>≈ 1 module + link</td><td class='num'>≈ 3 modules</td></tr>",
    ]
    return "".join(out)


if __name__ == "__main__":
    rows = summary()
    for k, r in rows.items():
        print(f"{k:7} a2 {r['a2']*1000:4.0f} fore {r['fore']*1000:4.0f} mass {r['mass']:.2f} "
              f"J2 grav {r['L'][2][0]:.2f} need {r['L'][2][1]:.2f} margin {r['margin'][2]:.2f} ratio1.5 1:{r['ratio15']} "
              f"J3 {r['L'][3][1]:.2f} J4 {r['L'][4][1]:.2f} ({r['margin'][4]:.1f}x)")
        print("   J2 by part: " + ", ".join(f"{n} {G*m*x:.2f}" for n, (m, x) in r["parts"].items()))
    print("floor inline", [round(v * 1000) for v in floor_inline()], "floor crx", [round(v * 1000) for v in floor_crx()])
    if len(sys.argv) > 1:
        tpl = open(__file__.rsplit("/", 1)[0] + "/inline_template.html").read()
        tpl = (tpl.replace("{{INLINE_SIDE}}", side_svg("inline", rows)).replace("{{CRX_SIDE}}", side_svg("crx", rows))
               .replace("{{INLINE_FOLD}}", fold_inline_svg(rows)).replace("{{TABLE}}", table(rows))
               .replace("{{IN_G}}", f"{rows['inline']['L'][2][0]:.2f}").replace("{{CRX_G}}", f"{rows['crx']['L'][2][0]:.2f}")
               .replace("{{IN_M}}", f"{rows['inline']['margin'][2]:.2f}").replace("{{CRX_M}}", f"{rows['crx']['margin'][2]:.2f}"))
        open(sys.argv[1], "w").write(tpl)
        print("wrote", sys.argv[1])
