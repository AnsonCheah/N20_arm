"""Where the stiff bearing sits in a forearm-roll J4, and how large its tilting load is.
Uses the B601-style in-line layout from calc/inline_layout.py (500 mm reach, slim joints).
Run: python3 calc/j4_bearing.py [out.html]
"""
import math, sys
sys.path.insert(0, __file__.rsplit("/", 1)[0])
import inline_layout as IL
from torque_budget import G, PAYLOAD, LINK_KG_PER_M

r = IL.summary()["inline"]
a2, fore = r["a2"], r["fore"]
xw = a2 + fore
x_face = a2 + IL.RB + IL.GAP + IL.LS          # J4 output face (bearing) from J2 axis
loads = [("forearm tube", LINK_KG_PER_M * (xw - x_face), (x_face + xw) / 2),
         ("J5", IL.MS, xw), ("J6", IL.MS, xw + IL.J6_C), ("payload", PAYLOAD, a2 + fore + IL.D6)]
M = G * sum(m * (x - x_face) for _, m, x in loads)        # tilting moment on the J4 bearing
F = G * sum(m for _, m, _ in loads)                        # shear on the J4 bearing
tau4 = r["L"][4][0]                                        # J4 drive torque (bent wrist)
lever = a2 + fore + IL.D6 - x_face                         # bearing -> tool0
# tilt play -> droop at tool0
pair_spacing = 0.004                                       # 2 x 4 mm bearings back to back: centre distance
clear = 8e-6                                               # radial clearance of a small deep-groove bearing (C0-ish)
tilt_pair = 2 * clear / pair_spacing
rows = [("2 × 6704 deep groove (20×27×4), back to back", tilt_pair),
        ("1 × 6804 deep groove (20×32×7)", 2 * clear / 0.0035 * 1.5),
        ("1 × CRBT155A crossed roller (15×26×5), preloaded", 0.0002)]
if __name__ == "__main__":
    print(f"J4 output face at {x_face*1000:.0f} mm from J2; bearing -> tool0 {lever*1000:.0f} mm")
    print(f"tilting moment on J4 bearing {M:.2f} N·m, shear {F:.1f} N, J4 drive torque {tau4:.2f} N·m")
    for n, t in rows:
        print(f"  {n:52} tilt {math.degrees(t):.3f} deg -> droop at tool0 {t*lever*1000:.2f} mm")
    if len(sys.argv) > 1:
        S = 2.2
        X = lambda x: 120 + (x - a2) * 1000 * S          # elbow at x=120
        Y0 = 140; h = IL.DOGLEG * 1000 * S
        yf = Y0 + h
        rb, rs, bw = IL.RB * 1000 * S, IL.RS * 1000 * S, 2 * IL.BEAM_R * 1000 * S
        j4s = a2 + IL.RB + IL.GAP
        o = [f'<svg width="{int(X(a2+fore+IL.D6)+90)}" viewBox="0 0 {int(X(a2+fore+IL.D6)+90)} 400" role="img" aria-label="J4 bearing location">',
             '<defs><marker id="ar" markerWidth="8" markerHeight="8" refX="4" refY="4" orient="auto"><path d="M0,0 L8,4 L0,8 z" class="arrowhead"/></marker></defs>',
             '<rect width="100%" height="100%" fill="url(#grid)"/>']
        o.append(f'<rect x="0" y="{Y0-bw/2}" width="{X(a2)}" height="{bw}" class="t"/>')
        o.append(f'<text x="6" y="{Y0-bw/2-6}" class="lbl" style="text-anchor:start">← J2</text>')
        o.append(f'<polyline points="{X(a2)},{Y0} {X(a2+0.012)},{yf} {X(j4s)},{yf}" class="tube" fill="none" stroke-width="{bw}"/>')
        # J4 module in section: housing (fixed to the dogleg), motor, cycloid, crossed roller, output hub
        mot0, mot1 = j4s, j4s + 0.024
        cyc1 = mot1 + 0.0115
        brg0, brg1 = cyc1 + 0.002, cyc1 + 0.002 + 0.005
        out1 = j4s + IL.LS
        o.append(f'<rect x="{X(mot0)}" y="{yf-rs}" width="{(cyc1-mot0)*1000*S}" height="{2*rs}" class="hous"/>')
        o.append(f'<rect x="{X(mot0)+3}" y="{yf-rs*0.8}" width="{(mot1-mot0)*1000*S-6}" height="{1.6*rs}" class="rot"/>')
        o.append(f'<text x="{X((mot0+mot1)/2)}" y="{yf+rs+14}" class="in2">motor</text>')
        o.append(f'<rect x="{X(mot1)}" y="{yf-rs*0.85}" width="{(cyc1-mot1)*1000*S}" height="{1.7*rs}" class="disc"/>')
        o.append(f'<text x="{X((mot1+cyc1)/2)+4}" y="{yf+rs+26}" class="in2">cycloid</text>')
        o.append(f'<rect x="{X(brg0)}" y="{yf-rs*0.95}" width="{(out1-brg0)*1000*S}" height="{1.9*rs}" class="hous"/>')
        o.append(f'<rect x="{X(brg0)-2}" y="{yf-rs*0.62}" width="{(out1-brg0)*1000*S+4}" height="{1.24*rs}" class="outp"/>')
        for sgn in (-1, 1):
            yb = yf + sgn * rs * 0.78
            o.append(f'<rect x="{X(brg0)}" y="{yb-5}" width="{(brg1-brg0)*1000*S}" height="10" class="brg"/>')
            o.append(f'<line x1="{X(brg0)}" y1="{yb-5}" x2="{X(brg1)}" y2="{yb+5}" class="brgx"/><line x1="{X(brg0)}" y1="{yb+5}" x2="{X(brg1)}" y2="{yb-5}" class="brgx"/>')
        o.append(f'<rect x="{X(brg0)-6}" y="{yf-rs-8}" width="{(brg1-brg0)*1000*S+12}" height="{2*rs+16}" class="hi" rx="4"/>')
        o.append(f'<line x1="{X(brg0)+5}" y1="{yf-rs-8}" x2="{X(brg0)+60}" y2="{Y0-50}" class="mom"/>')
        o.append(f'<text x="{X(brg0)+64}" y="{Y0-62}" class="hl" style="text-anchor:start">STIFF BEARING HERE</text>')
        o.append(f'<text x="{X(brg0)+64}" y="{Y0-47}" class="lbl" style="text-anchor:start">J4 output bearing (crossed roller)</text>')
        o.append(f'<path d="M {X(brg0)-26} {yf+rs+40} A 32 32 0 0 0 {X(brg0)+38} {yf+rs+40}" class="mom" marker-end="url(#ar)"/>')
        o.append(f'<text x="{X(brg0)+6}" y="{yf+rs+92}" class="hl" style="text-anchor:middle">tilting moment {M:.2f} N·m</text>')
        o.append(f'<text x="{X(brg0)+6}" y="{yf+rs+108}" class="lbl">J4 housing on the dogleg · J4 output turns the forearm</text>')
        # forearm and wrist
        o.append(f'<rect x="{X(out1)}" y="{yf-bw/2}" width="{X(xw)-X(out1)}" height="{bw}" class="t"/>')
        o.append(f'<circle cx="{X(xw)}" cy="{yf}" r="{rs}" class="s"/><text x="{X(xw)}" y="{yf+5}" class="in">J5</text>')
        x6 = xw + IL.RS
        o.append(f'<rect x="{X(x6)}" y="{yf-rs}" width="{IL.LS*1000*S}" height="{2*rs}" rx="4" class="s"/><text x="{X(x6)+IL.LS*500*S}" y="{yf+5}" class="in">J6</text>')
        xt = a2 + fore + IL.D6
        o.append(f'<rect x="{X(xt)-5}" y="{yf-18}" width="5" height="36" class="ink"/><rect x="{X(xt)}" y="{yf-17}" width="32" height="34" rx="3" class="p"/>')
        o.append(f'<circle cx="{X(a2)}" cy="{Y0}" r="{rb}" class="b"/><text x="{X(a2)}" y="{Y0+5}" class="in">J3</text>')
        for n, m, x in loads:
            L = 18 + m * 160
            o.append(f'<line x1="{X(x)}" y1="{yf+rs+4}" x2="{X(x)}" y2="{yf+rs+4+L}" class="wt" marker-end="url(#ar)"/>')
            o.append(f'<text x="{X(x)}" y="{yf+rs+18+L}" class="lbl">{m*1000:.0f} g</text>')
        o.append(f'<g class="dim"><line x1="{X(x_face)}" y1="38" x2="{X(xt)}" y2="38"/><line x1="{X(x_face)}" y1="32" x2="{X(x_face)}" y2="44"/><line x1="{X(xt)}" y1="32" x2="{X(xt)}" y2="44"/></g>')
        o.append(f'<text x="{(X(x_face)+X(xt))/2}" y="30" class="lbl">bearing → tool0 {lever*1000:.0f} mm (lever for tilt play)</text>')
        o.append('</svg>')
        svg = "\n".join(o)
        trs = "".join(f"<tr><td>{n}</td><td class='num'>{math.degrees(t):.2f}°</td><td class='num'>{t*lever*1000:.2f} mm</td></tr>" for n, t in rows)
        tpl = open(__file__.rsplit("/", 1)[0] + "/j4_template.html").read()
        tpl = (tpl.replace("{{SVG}}", svg).replace("{{M}}", f"{M:.2f}").replace("{{F}}", f"{F:.1f}")
               .replace("{{T4}}", f"{tau4:.2f}").replace("{{LEVER}}", f"{lever*1000:.0f}").replace("{{ROWS}}", trs)
               .replace("{{RATIO}}", f"{M/tau4:.0f}"))
        open(sys.argv[1], "w").write(tpl); print("wrote", sys.argv[1])
