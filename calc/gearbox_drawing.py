"""Cycloidal reducer layout for the 4015 (large) and 2808 (small) joints: geometry checks,
contact stress by disc material, and a to-scale 2D drawing (end view + axial section).

Run: python3 calc/gearbox_drawing.py [out.html]
"""
import math
import sys
import numpy as np

# ------------------------------------------------------------------ designs
# All lengths in mm. z = 0 is the motor rotor top face; + is toward the output.
LARGE = dict(
    name="Large joint · 4015 · J2 at 1:32", ratio=32, R=24.0, pin_d=3.0, e=0.55,
    housing_od=56.0, rotor_od=45.0, rotor_h=21.0, stator_base=4.0, plate=2.0,
    cam_flange_d=26.0, cam_flange_t=3.0, screw_pcd=19.0, screw="M2.5", head_d=4.5, key_d=2.0,
    disc_brg=("6802", 15.0, 24.0, 5.0), out_pins=8, out_pin_d=3.0, out_pcd=34.0,
    carrier_d=40.0, carrier_t=3.0, out_brg=("61807", 35.0, 47.0, 7.0), n_out_brg=2,
    hollow=6.0, post_r=26.0, post_d=4.0, gap=0.5, electronics=25.0,
    torque_need=4.27, torque_peak=8.0)
SMALL = dict(
    name="Small joint · 2808 · J4 at 1:30", ratio=30, R=18.0, pin_d=2.0, e=0.40,
    housing_od=44.0, rotor_od=35.0, rotor_h=16.0, stator_base=4.0, plate=2.0,
    cam_flange_d=24.0, cam_flange_t=3.0, screw_pcd=16.0, screw="M3", head_d=5.5, key_d=2.5,
    disc_brg=("6700", 10.0, 15.0, 4.0), out_pins=6, out_pin_d=2.0, out_pcd=24.0,
    carrier_d=28.0, carrier_t=2.5, out_brg=("61805", 25.0, 37.0, 7.0), n_out_brg=2,
    hollow=4.5, post_r=20.0, post_d=3.0, gap=0.5, electronics=23.0,
    torque_need=0.39, torque_peak=2.0)

# Slim versions: gearbox OD = motor OD + 1 mm. The link bracket (one side) joins the
# stator plate and the pin ring, so no cage posts go around the rotor.
LARGE_SLIM = dict(LARGE, name="Large joint · 4015 · J2 at 1:32 · slim", R=20.0, pin_d=2.5, e=0.45,
                  housing_od=46.0, cam_flange_t=2.5, disc_brg=("6702", 15.0, 21.0, 4.0),
                  out_pin_d=2.5, out_pcd=29.0, carrier_d=33.0, carrier_t=2.5,
                  out_brg=("RB2008 crossed roller", 20.0, 36.0, 8.0), n_out_brg=1, bracket=True)
SMALL_SLIM = dict(SMALL, name="Small joint · 2808 · J4 at 1:30 · slim", R=15.5, pin_d=2.0, e=0.35,
                  housing_od=36.0, cam_flange_t=2.5, disc_brg=("6700", 10.0, 15.0, 4.0),
                  out_pin_d=2.0, out_pcd=21.6, carrier_d=25.0, carrier_t=2.0,
                  out_brg=("CRBT155A crossed roller", 15.0, 26.0, 5.0), n_out_brg=1, bracket=True)

MATERIALS = {   # E (GPa), Poisson, density (g/cm3), allowable contact pressure (MPa, rough, long-term)
    "MJF PA12": (1.8, 0.40, 1.01, 25),
    "7075-T6 aluminium, hard anodised": (71.7, 0.33, 2.81, 450),
    "Laser-cut steel (S355 / 304)": (200.0, 0.30, 7.85, 600),
}


def cycloid(d, n=4000):
    """Disc profile (x, y) in the disc frame. N = number of ring pins, disc has N-1 lobes."""
    N, R, rr, E = d["ratio"] + 1, d["R"], d["pin_d"] / 2, d["e"]
    t = np.linspace(0, 2 * np.pi, n, endpoint=False)
    psi = np.arctan2(np.sin((1 - N) * t), R / (E * N) - np.cos((1 - N) * t))
    x = R * np.cos(t) - rr * np.cos(t + psi) - E * np.cos(N * t)
    y = -R * np.sin(t) + rr * np.sin(t + psi) + E * np.sin(N * t)
    return x, y


def pin_centres(d):
    N = d["ratio"] + 1
    a = 2 * np.pi * np.arange(N) / N
    return d["R"] * np.cos(a), d["R"] * np.sin(a)


def mesh_shift(d):
    """Find the disc-centre offset (along x) that makes the profile touch the pins."""
    x, y = cycloid(d)
    px, py = pin_centres(d)
    best = None
    for sx in (d["e"], -d["e"]):
        dist = np.min(np.hypot(x[None, :] + sx - px[:, None], y[None, :] - py[:, None]), axis=1)
        err = np.max(np.abs(np.sort(dist)[: len(px) // 3] - d["pin_d"] / 2))
        overlap = np.min(dist) - d["pin_d"] / 2
        score = (overlap < -0.02, err)
        if best is None or score < best[0]:
            best = (score, sx, overlap)
    return best[1], best[2]


def _cross(u, v):
    return u[..., 0] * v[..., 1] - u[..., 1] * v[..., 0]


def self_intersects(x, y):
    p = np.c_[x, y]
    q = np.roll(p, -1, axis=0)
    n = len(p)
    for i in range(0, n, 4):
        a, b = p[i], q[i]
        c, dd = p, q
        d1 = _cross(b - a, c - a); d2 = _cross(b - a, dd - a)
        d3 = _cross(dd - c, a - c); d4 = _cross(dd - c, b - c)
        hit = (d1 * d2 < 0) & (d3 * d4 < 0)
        hit[max(i - 2, 0):i + 3] = False
        if i < 3: hit[-3:] = False
        if hit.any():
            return True
    return False


def checks(d):
    N, R, rr, E = d["ratio"] + 1, d["R"], d["pin_d"] / 2, d["e"]
    k1 = E * N / R
    x, y = cycloid(d)
    r = np.hypot(x, y)
    root, tip = r.min(), r.max()
    pitch = 2 * np.pi * R / N
    hole_d = d["out_pin_d"] + 2 * E + 0.1
    brg_r = d["disc_brg"][2] / 2
    inner_wall = d["out_pcd"] / 2 - hole_d / 2 - brg_r
    outer_wall = root - (d["out_pcd"] / 2 + hole_d / 2)
    lobe_r = d["disc_brg"][1] / 2
    key_clear = (d["screw_pcd"] / 2 - d["key_d"] / 2) - (lobe_r + E)
    hollow_wall = lobe_r - d["hollow"] / 2 - E
    pin_wall = d["housing_od"] / 2 - (R + rr)
    post_clear = (d["housing_od"] / 2 - d["rotor_od"] / 2) if d.get("bracket") else \
        d["post_r"] - d["post_d"] / 2 - d["rotor_od"] / 2
    shift, overlap = mesh_shift(d)
    return dict(K1=k1, pitch=pitch, pin_gap=pitch - 2 * rr, root=root, tip=tip, hole_d=hole_d,
                inner_wall=inner_wall, outer_wall=outer_wall, key_clear=key_clear, hollow_wall=hollow_wall,
                pin_wall=pin_wall, post_clear=post_clear, loops=self_intersects(x, y), shift=shift,
                overlap=overlap)


def stack(d):
    """Axial positions (mm) of each part above the rotor top face."""
    g = d["gap"]
    z = {}
    z["cam_flange"] = (0, d["cam_flange_t"])
    w = d["disc_brg"][3]
    z["disc1"] = (z["cam_flange"][1] + g, z["cam_flange"][1] + g + w)
    z["disc2"] = (z["disc1"][1] + g, z["disc1"][1] + g + w)
    z["carrier"] = (z["disc2"][1] + g, z["disc2"][1] + g + d["carrier_t"])
    bw = d["out_brg"][3] * d["n_out_brg"]
    z["out_brg"] = (z["carrier"][1], z["carrier"][1] + bw)
    z["top"] = z["out_brg"][1] + 1.0
    z["motor"] = (-(d["rotor_h"] + d["stator_base"]), 0)
    z["plate"] = (z["motor"][0] - d["plate"], z["motor"][0])
    return z


def contact(d, mat, torque):
    """Peak pin-disc contact pressure (Hertz line contact), two discs share the torque.
    F_max = 4 T_disc / (K1 * z * R)  (standard cycloid load estimate)."""
    E_, nu, _, _ = MATERIALS[mat]
    N, R, rr = d["ratio"] + 1, d["R"] / 1000, d["pin_d"] / 2000
    k1 = d["e"] * N / d["R"]
    t_disc = torque / 2
    F = 4 * t_disc / (k1 * d["ratio"] * R)
    b = d["disc_brg"][3] / 1000
    Es = 1 / ((1 - nu ** 2) / (E_ * 1e9) + (1 - 0.3 ** 2) / 200e9)
    p = math.sqrt(F * Es / (math.pi * b * rr))
    return F, p / 1e6


def disc_mass(d, mat):
    x, y = cycloid(d)
    area = 0.5 * abs(np.dot(x, np.roll(y, 1)) - np.dot(y, np.roll(x, 1)))
    hole = math.pi * (d["disc_brg"][2] / 2) ** 2 + d["out_pins"] * math.pi * (checks(d)["hole_d"] / 2) ** 2
    vol = (area - hole) * d["disc_brg"][3] / 1000          # cm3
    return vol * MATERIALS[mat][2]


# ------------------------------------------------------------------ drawing
def end_view(d, s=5.0):
    c = checks(d)
    W = d["housing_od"] * s + (100 if d.get("bracket") else 60)
    Hh = d["housing_od"] * s + 90
    cx = cy = (d["housing_od"] * s + 60) / 2
    P = lambda x, y: (cx + x * s, cy - y * s)
    o = [f'<svg width="{W:.0f}" viewBox="0 0 {W:.0f} {Hh:.0f}" role="img" aria-label="End view {d["name"]}">',
         '<rect width="100%" height="100%" fill="url(#grid)"/>']
    circ = lambda x, y, r, cls, extra="": o.append(
        f'<circle cx="{P(x,y)[0]:.2f}" cy="{P(x,y)[1]:.2f}" r="{r*s:.2f}" class="{cls}" {extra}/>')
    circ(0, 0, d["housing_od"] / 2, "housing")
    circ(0, 0, d["R"] + d["pin_d"] / 2 + 0.3, "cut")
    circ(0, 0, d["rotor_od"] / 2, "hidden")
    if not d.get("bracket"):
        for k in range(3):
            a = math.pi / 2 + 2 * math.pi * k / 3
            circ(d["post_r"] * math.cos(a), d["post_r"] * math.sin(a), d["post_d"] / 2, "hidden")
    else:
        r0 = d["housing_od"] / 2
        x0, y0 = P(r0, 10); x1, y1 = P(r0 + 3, -10)
        o.append(f'<rect x="{x0:.1f}" y="{y0:.1f}" width="{x1-x0:.1f}" height="{y1-y0:.1f}" class="bracket"/>')
        o.append(f'<text x="{x1+4:.1f}" y="{(y0+y1)/2+4:.1f}" class="lbl" style="text-anchor:start">link</text>')
    sx = c["shift"]
    x, y = cycloid(d)
    pts = " ".join(f"{P(a + sx, b)[0]:.2f},{P(a + sx, b)[1]:.2f}" for a, b in zip(x[::2], y[::2]))
    o.append(f'<polygon points="{pts}" class="disc"/>')
    circ(sx, 0, d["disc_brg"][2] / 2, "brg")
    circ(sx, 0, d["disc_brg"][1] / 2, "lobe")
    circ(0, 0, d["hollow"] / 2, "bore")
    for k in range(d["out_pins"]):
        a = 2 * math.pi * (k + 0.5) / d["out_pins"]
        hx, hy = d["out_pcd"] / 2 * math.cos(a), d["out_pcd"] / 2 * math.sin(a)
        circ(hx + sx, hy, c["hole_d"] / 2, "hole")
        circ(hx, hy, d["out_pin_d"] / 2, "pin")
    px, py = pin_centres(d)
    for a, b in zip(px, py):
        circ(a, b, d["pin_d"] / 2, "pin")
    for k in range(4):
        a = math.pi / 4 + k * math.pi / 2
        circ(d["screw_pcd"] / 2 * math.cos(a), d["screw_pcd"] / 2 * math.sin(a), d["head_d"] / 2, "screw")
    # dims
    y0 = cy + d["housing_od"] / 2 * s + 18
    o.append(f'<g class="dim"><line x1="{cx - d["housing_od"]/2*s}" y1="{y0}" x2="{cx + d["housing_od"]/2*s}" y2="{y0}"/>'
             f'<line x1="{cx - d["housing_od"]/2*s}" y1="{y0-5}" x2="{cx - d["housing_od"]/2*s}" y2="{y0+5}"/>'
             f'<line x1="{cx + d["housing_od"]/2*s}" y1="{y0-5}" x2="{cx + d["housing_od"]/2*s}" y2="{y0+5}"/></g>')
    o.append(f'<text x="{cx}" y="{y0+16}" class="lbl">Ø{d["housing_od"]:.0f} housing</text>')
    o.append(f'<text x="{cx}" y="22" class="lbl">{d["ratio"]+1} pins Ø{d["pin_d"]:g} / Ø{2*d["R"]:g} · {d["ratio"]} lobes · e {d["e"]}</text>')
    o.append('</svg>')
    return "\n".join(o)


def section(d, s=5.0):
    z = stack(d)
    zmin, zmax = z["plate"][0] - 4, z["top"] + 4
    rmax = d["housing_od"] / 2 + (12 if d.get("bracket") else 8)
    W, H = 2 * rmax * s + 150, (zmax - zmin) * s + 50
    cx = rmax * s + 10
    X = lambda r: cx + r * s
    Z = lambda zz: 20 + (zmax - zz) * s
    o = [f'<svg width="{W:.0f}" viewBox="0 0 {W:.0f} {H:.0f}" role="img" aria-label="Section {d["name"]}">',
         '<rect width="100%" height="100%" fill="url(#grid)"/>']

    def rect(r0, r1, z0, z1, cls, mirror=True, label=None):
        for sg in ((1, -1) if mirror else (1,)):
            a, b = sorted((X(sg * r0), X(sg * r1)))
            o.append(f'<rect x="{a:.2f}" y="{Z(z1):.2f}" width="{b-a:.2f}" height="{(z1-z0)*s:.2f}" class="{cls}"/>')

    def brg(r0, r1, z0, z1):
        for sg in (1, -1):
            a, b = sorted((X(sg * r0), X(sg * r1)))
            o.append(f'<rect x="{a:.2f}" y="{Z(z1):.2f}" width="{b-a:.2f}" height="{(z1-z0)*s:.2f}" class="brgs"/>'
                     f'<line x1="{a:.2f}" y1="{Z(z1):.2f}" x2="{b:.2f}" y2="{Z(z0):.2f}" class="brgx"/>'
                     f'<line x1="{a:.2f}" y1="{Z(z0):.2f}" x2="{b:.2f}" y2="{Z(z1):.2f}" class="brgx"/>')

    E, R, rp = d["e"], d["R"], d["pin_d"] / 2
    root = checks(d)["root"]
    # plate, motor
    rect(d["hollow"] / 2 + 3, max(d["housing_od"], d["rotor_od"] + 2) / 2, *z["plate"], "alu")
    rect(0, d["rotor_od"] / 2, z["motor"][0], z["motor"][0] + d["stator_base"], "motor", label="stator base")
    rect(0, d["rotor_od"] / 2, z["motor"][0] + d["stator_base"], 0, "rotor")
    rect(0, d["hollow"] / 2, z["plate"][0], z["top"], "void")
    # load path from stator plate to the fixed pin ring
    if not d.get("bracket"):
        rect(d["post_r"] - d["post_d"] / 2, d["post_r"] + d["post_d"] / 2, z["plate"][1], z["cam_flange"][1] + 0.5, "post")
    else:
        ho = d["housing_od"] / 2
        rect(ho + 0.3, ho + 3.3, z["plate"][0], z["carrier"][1], "bracket", mirror=False)
        rect(d["rotor_od"] / 2 - 1, ho + 0.3, z["plate"][0], z["plate"][1], "bracket", mirror=False)
        o.append(f'<text x="{X(ho+3.3)+4:.1f}" y="{Z(z["plate"][0])+14:.1f}" class="lbl" style="text-anchor:start">link bracket</text>')
    # housing: pin ring + bearing seat
    rect(R + rp + 0.3, d["housing_od"] / 2, z["cam_flange"][1] + 0.5, z["carrier"][1], "housing")
    rect(d["out_brg"][2] / 2, d["housing_od"] / 2, *z["out_brg"], "housing")
    rect(d["out_brg"][1] / 2 - 1.5, d["housing_od"] / 2, z["out_brg"][1], z["out_brg"][1] + 1.0, "housing")
    # cam
    rect(d["hollow"] / 2, d["cam_flange_d"] / 2, *z["cam_flange"], "cam")
    lr = d["disc_brg"][1] / 2
    for (z0, z1), sg in ((z["disc1"], 1), (z["disc2"], -1)):
        a, b = X(-lr + sg * E), X(lr + sg * E)
        o.append(f'<rect x="{min(a,b):.2f}" y="{Z(z1):.2f}" width="{abs(b-a):.2f}" height="{(z1-z0)*s:.2f}" class="cam"/>')
        o.append(f'<rect x="{X(-d["hollow"]/2):.2f}" y="{Z(z1):.2f}" width="{d["hollow"]*s:.2f}" height="{(z1-z0)*s:.2f}" class="void"/>')
        # discs: from bearing OD to root/tip (shifted)
        for side in (1, -1):
            ri = side * (d["disc_brg"][2] / 2) + sg * E
            ro = side * ((root + R - rp + E) / 2 + 0.4) + sg * E
            a, b = sorted((X(ri), X(ro)))
            o.append(f'<rect x="{a:.2f}" y="{Z(z1):.2f}" width="{b-a:.2f}" height="{(z1-z0)*s:.2f}" class="disc"/>')
            # disc bearing
            r0, r1 = sorted((side * lr + sg * E, side * d["disc_brg"][2] / 2 + sg * E), key=abs)
            a, b = sorted((X(r0), X(r1)))
            o.append(f'<rect x="{a:.2f}" y="{Z(z1):.2f}" width="{b-a:.2f}" height="{(z1-z0)*s:.2f}" class="brgs"/>'
                     f'<line x1="{a:.2f}" y1="{Z(z1):.2f}" x2="{b:.2f}" y2="{Z(z0):.2f}" class="brgx"/>'
                     f'<line x1="{a:.2f}" y1="{Z(z0):.2f}" x2="{b:.2f}" y2="{Z(z1):.2f}" class="brgx"/>')
    # ring pins
    rect(R - rp, R + rp, z["disc1"][0] - 0.3, z["disc2"][1] + 0.3, "pinv")
    # output carrier, pins, hub
    rect(d["hollow"] / 2, d["carrier_d"] / 2, *z["carrier"], "out")
    rect(d["hollow"] / 2, d["out_brg"][1] / 2, z["out_brg"][0], z["top"], "out")
    rect(d["out_pcd"] / 2 - d["out_pin_d"] / 2, d["out_pcd"] / 2 + d["out_pin_d"] / 2,
         z["disc1"][0], z["carrier"][1], "pinv")
    brg(d["out_brg"][1] / 2, d["out_brg"][2] / 2, *z["out_brg"])
    # cam screws
    rect(d["screw_pcd"] / 2 - 1.1, d["screw_pcd"] / 2 + 1.1, -3.0, z["cam_flange"][1], "screw")
    # axis
    o.append(f'<line x1="{cx}" y1="{Z(zmax)}" x2="{cx}" y2="{Z(zmin)}" class="axis"/>')
    # dimensions
    xr = X(d["housing_od"] / 2) + (28 if d.get("bracket") else 10)
    for (z0, z1, lab) in ((0, z["top"], f'reducer {z["top"]:.1f}'), (z["plate"][0], 0, f'motor + plate {-z["plate"][0]:.0f}')):
        o.append(f'<g class="dim"><line x1="{xr}" y1="{Z(z1)}" x2="{xr}" y2="{Z(z0)}"/>'
                 f'<line x1="{xr-4}" y1="{Z(z1)}" x2="{xr+4}" y2="{Z(z1)}"/><line x1="{xr-4}" y1="{Z(z0)}" x2="{xr+4}" y2="{Z(z0)}"/></g>')
        o.append(f'<text x="{xr+6}" y="{(Z(z0)+Z(z1))/2+4}" class="lbl" style="text-anchor:start">{lab}</text>')
    o.append(f'<text x="{cx}" y="{Z(z["plate"][0])+30}" class="lbl">below the plate: encoder, driver, MCU ≈ {d["electronics"]:.0f} mm</text>')
    o.append('</svg>')
    return "\n".join(o)


def part_rows(d):
    c = checks(d); z = stack(d)
    rows = [
        ("Ring pins", f'{d["ratio"]+1} × Ø{d["pin_d"]:g} × {z["disc2"][1]-z["disc1"][0]+3:.0f} mm dowel, on Ø{2*d["R"]:g}'),
        ("Cycloid discs", f'2 × {d["ratio"]} lobes, {d["disc_brg"][3]:.0f} mm thick, root Ø{2*c["root"]:.1f}, tip Ø{2*c["tip"]:.1f}, e = {d["e"]}'),
        ("Disc bearings", f'2 × {d["disc_brg"][0]} ({d["disc_brg"][1]:.0f}×{d["disc_brg"][2]:.0f}×{d["disc_brg"][3]:.0f})'),
        ("Eccentric cam", f'flange Ø{d["cam_flange_d"]:g} × {d["cam_flange_t"]:g} + 2 lobes Ø{d["disc_brg"][1]:.0f} at ±{d["e"]} mm, bore Ø{d["hollow"]}'),
        ("Cam screws", f'4 × {d["screw"]} on Ø{d["screw_pcd"]:.0f}, counterbored in the flange'),
        ("Output pins", f'{d["out_pins"]} × Ø{d["out_pin_d"]:g} dowel on Ø{d["out_pcd"]:g}; disc holes Ø{c["hole_d"]:.1f}'),
        ("Output carrier + hub", f'carrier Ø{d["carrier_d"]:g} × {d["carrier_t"]:g}, hub Ø{d["out_brg"][1]:.0f}'),
        ("Output bearings", f'{d["n_out_brg"]} × {d["out_brg"][0]} ({d["out_brg"][1]:.0f}×{d["out_brg"][2]:.0f}×{d["out_brg"][3]:.0f}){", back to back" if d["n_out_brg"] > 1 else ""}'),
        ("Plate → pin ring", "link bracket on one side (part of the link)" if d.get("bracket") else
         f'3 × Ø{d["post_d"]:.0f} posts on Ø{2*d["post_r"]:.0f}, outside the rotor (Ø{d["rotor_od"]:.0f})'),
    ]
    return "".join(f"<tr><td>{a}</td><td>{b}</td></tr>" for a, b in rows)


def check_rows(d):
    c = checks(d)
    def row(name, val, lim, unit="mm", higher=True):
        ok = val >= lim if higher else val <= lim
        return (f'<tr><td>{name}</td><td class="num">{val:.2f} {unit}</td>'
                f'<td class="num">{"≥" if higher else "≤"} {lim} {unit}</td><td class="{"good" if ok else "bad"}">{"OK" if ok else "NO"}</td></tr>')
    return "".join([
        row("K1 = e·N/R (profile shape)", c["K1"], 0.85, "", higher=False),
        row("Gap between ring pins", c["pin_gap"], 1.0),
        row("Wall: disc bearing bore → output hole", c["inner_wall"], 1.5),
        row("Wall: output hole → disc root", c["outer_wall"], 1.5),
        row("Hex key clear of cam lobe", c["key_clear"], 0.2),
        row("Wall: hollow bore → lobe edge", c["hollow_wall"], 1.0),
        row("Housing wall outside ring pins", c["pin_wall"], 1.0),
        row("Bracket clear of rotor" if d.get("bracket") else "Cage post clear of rotor", c["post_clear"], 0.5),
        row("Profile overlaps a pin by", max(0.0, -c["overlap"]), 0.02, higher=False),
    ]) + f'<tr><td>Profile has no loops</td><td class="num">{"no loops" if not c["loops"] else "LOOPS"}</td><td></td><td class="{"good" if not c["loops"] else "bad"}">{"OK" if not c["loops"] else "NO"}</td></tr>'


def material_rows(designs):
    out = []
    for d in designs:
        for mat, (_, _, _, allow) in MATERIALS.items():
            F, p = contact(d, mat, d["torque_need"])
            F2, p2 = contact(d, mat, d["torque_peak"])
            m = 2 * disc_mass(d, mat)
            ok = p <= allow and p2 <= allow * 1.6
            out.append(f'<tr><td>{" ".join(d["name"].split(" · ")[0:1])}</td><td>{mat}</td><td class="num">{p:.0f}</td>'
                       f'<td class="num">{p2:.0f}</td><td class="num">{allow}</td><td class="num">{m:.0f} g</td>'
                       f'<td class="{"good" if ok else "bad"}">{"OK" if ok else "too high"}</td></tr>')
    return "".join(out)


def compare_rows():
    rows = []
    for std, slim in ((LARGE, LARGE_SLIM), (SMALL, SMALL_SLIM)):
        for d, tag in ((std, "first draft"), (slim, "slim")):
            z = stack(d)
            _, p_st = contact(d, "Laser-cut steel (S355 / 304)", d["torque_need"])
            _, p_pa = contact(d, "MJF PA12", d["torque_need"])
            rows.append(f'<tr><td>{d["name"].split(" · ")[1]} · {tag}</td><td class="num">Ø{d["housing_od"]:.0f}</td>'
                        f'<td class="num">{z["top"]:.1f}</td><td class="num">{z["top"]-z["plate"][0]+d["electronics"]:.0f}</td>'
                        f'<td class="num">{d["disc_brg"][3]:.0f}</td><td>{d["n_out_brg"]} × {d["out_brg"][0]}</td>'
                        f'<td class="num">{p_st:.0f}</td><td class="num">{p_pa:.0f}</td></tr>')
    return "".join(rows)


if __name__ == "__main__":
    for d in (LARGE, SMALL, LARGE_SLIM, SMALL_SLIM):
        c = checks(d); z = stack(d)
        print(d["name"], {k: (round(v, 2) if isinstance(v, float) else v) for k, v in c.items()})
        print("  stack", {k: tuple(round(x, 1) for x in v) if isinstance(v, tuple) else round(v, 1) for k, v in z.items()})
        print(f"  joint length: plate bottom -> output face {z['top']-z['plate'][0]:.1f} mm, + electronics {d['electronics']} mm "
              f"= {z['top']-z['plate'][0]+d['electronics']:.0f} mm")
        for mat in MATERIALS:
            F, p = contact(d, mat, d["torque_need"]); F2, p2 = contact(d, mat, d["torque_peak"])
            print(f"  {mat:36} F {F:5.1f} N  p {p:5.0f} MPa (need)  p {p2:5.0f} MPa (peak)  2 discs {2*disc_mass(d, mat):5.1f} g")
    if len(sys.argv) > 1:
        tpl = open(__file__.rsplit("/", 1)[0] + "/gearbox_template.html").read()
        for key, d in (("L", LARGE_SLIM), ("S", SMALL_SLIM)):
            z = stack(d)
            tpl = (tpl.replace(f"{{{{{key}_NAME}}}}", d["name"]).replace(f"{{{{{key}_END}}}}", end_view(d))
                   .replace(f"{{{{{key}_SEC}}}}", section(d)).replace(f"{{{{{key}_PARTS}}}}", part_rows(d))
                   .replace(f"{{{{{key}_CHECKS}}}}", check_rows(d))
                   .replace(f"{{{{{key}_RED}}}}", f'{z["top"]:.1f}')
                   .replace(f"{{{{{key}_LEN}}}}", f'{z["top"]-z["plate"][0]+d["electronics"]:.0f}'))
        tpl = tpl.replace("{{MATS}}", material_rows((LARGE_SLIM, SMALL_SLIM))).replace("{{COMPARE}}", compare_rows())
        open(sys.argv[1], "w").write(tpl)
        print("wrote", sys.argv[1])
