"""Fair layout comparison built from the real joint module sizes.

Rules (all layouts):
  * reach R = horizontal distance J2 axis -> flange face, arm straight out (J1 axis passes through J2).
  * the elbow (first pitch joint after J2) is at the same place, a2, in all layouts.
  * all small joints are 2808, all large joints are 4015.
  * worst gravity pose: arm horizontal, wrist straight out.

Layouts:
  ur  : J1 yaw | J2 pitch | J3 pitch (elbow) | J4 pitch | J5 yaw (beside J4) | J6 roll
  crx : J1 yaw | J2 pitch | J3 pitch (elbow) | J4 forearm roll (next to elbow) | J5 pitch | J6 roll
  srs : J1 yaw | J2 pitch | J3 upper-arm roll | J4 pitch (elbow) | J5 pitch | J6 roll   (Panda-like, minus one wrist joint)

Run: python3 calc/layout_compare.py
"""
import math
import sys
sys.path.insert(0, __file__.rsplit("/", 1)[0])
from torque_budget import M4015, M2808, Joint, G, LINK_KG_PER_M, PAYLOAD, ALPHA, TARGET  # noqa: E402

COOL = "open_al"
GAP = 0.004                      # m, clearance between modules
BIG = dict(r=0.028, L=0.075, m=0.275)
SMALL = dict(r=0.022, L=0.061, m=0.145)
FLANGE = 0.005
# wrist end, same in all layouts: J6 roll module after the last pitch/yaw joint
J6_C = SMALL["r"] + SMALL["L"] / 2                 # J6 centre from the last wrist axis
D6 = SMALL["r"] + SMALL["L"] + FLANGE              # last wrist axis -> flange (0.088 m)
CRX_SIDE = 0.040                 # m, J5/J6 side offset from the forearm roll axis (CRX)


def big(r):
    return Joint(M4015, r, BIG["m"] - M4015.mass)


def small(r):
    return Joint(M2808, r, SMALL["m"] - M2808.mass)


def geometry(style, R, a2):
    """Return dict of named point masses (kg, x from J2 axis) and the wrist axis x."""
    xw = R - D6                                    # last wrist axis
    tube = LINK_KG_PER_M
    if style == "ur":
        parts = {"upper tube": (tube * a2, a2 / 2), "J3": (BIG["m"], a2),
                 "forearm tube": (tube * (xw - a2), (a2 + xw) / 2),
                 "J4": (SMALL["m"], xw), "J5": (SMALL["m"], xw), "J6": (SMALL["m"], xw + J6_C)}
    elif style == "crx":
        x4 = a2 + BIG["r"] + GAP + SMALL["L"] / 2
        parts = {"upper tube": (tube * a2, a2 / 2), "J3": (BIG["m"], a2), "J4": (SMALL["m"], x4),
                 "forearm tube": (tube * (xw - x4), (x4 + xw) / 2),
                 "J5": (SMALL["m"], xw), "J6": (SMALL["m"], xw + J6_C)}
    else:  # srs
        x3 = BIG["r"] + GAP + BIG["L"] / 2
        parts = {"J3 (roll)": (BIG["m"], x3), "upper tube": (tube * a2, a2 / 2), "J4": (BIG["m"], a2),
                 "forearm tube": (tube * (xw - a2), (a2 + xw) / 2),
                 "J5": (SMALL["m"], xw), "J6": (SMALL["m"], xw + J6_C)}
    parts["payload"] = (PAYLOAD, R)
    return parts, xw


def joints_for(style):
    if style == "srs":
        return {1: big(20), 2: big(30), 3: big(25), 4: big(25), 5: small(25), 6: small(15)}
    if style == "crx":
        return {1: big(20), 2: big(30), 3: big(25), 4: small(30), 5: small(25), 6: small(15)}
    return {1: big(20), 2: big(30), 3: big(25), 4: small(25), 5: small(25), 6: small(15)}


def loads(style, R, a2):
    """Needed torque (gravity + acceleration) for each joint, worst pose."""
    parts, xw = geometry(style, R, a2)
    pts = list(parts.values())

    def about(x0, sel):
        g = G * sum(m * (x - x0) for m, x in sel if x > x0)
        i = sum(m * (x - x0) ** 2 for m, x in sel if x > x0)
        return g, i

    wrist_tail = [(SMALL["m"], J6_C), (PAYLOAD, D6)]      # J6 + payload after last wrist axis
    tail = (G * sum(m * x for m, x in wrist_tail), sum(m * x * x for m, x in wrist_tail))
    out = {1: (0.0, about(0, pts)[1]), 2: about(0, pts)}
    if style == "ur":
        out[3] = about(a2, pts)
        out[4] = tail                     # J4 pitch: J5 on axis, J6 + payload out
        out[5] = tail                     # J5: worst when J4 turns it horizontal
    elif style == "crx":
        out[3] = about(a2, pts)
        # forearm roll: side offset of J5+J6+payload, plus J6+payload when J5 bends 90 deg
        side = (SMALL["m"] * 2 + PAYLOAD) * CRX_SIDE
        out[4] = (G * side + tail[0], tail[1] + side * CRX_SIDE)
        out[5] = tail
    else:
        out[4] = about(a2, pts)           # elbow
        out[3] = out[4]                   # upper-arm roll: worst when it turns the bent forearm sideways
        out[5] = tail
    out[6] = (G * PAYLOAD * 0.02, PAYLOAD * 0.02 ** 2)
    return {k: (g, g + i * ALPHA) for k, (g, i) in out.items()}


def floor(style):
    """Smallest reach when the modules nearly touch (GAP between them)."""
    a2 = 2 * BIG["r"] + GAP if style != "srs" else BIG["r"] + GAP + BIG["L"] + GAP + BIG["r"]
    if style == "ur":
        fore = BIG["r"] + GAP + SMALL["r"]
    elif style == "crx":
        fore = BIG["r"] + GAP + SMALL["L"] + GAP + SMALL["r"]
    else:
        fore = BIG["r"] + GAP + SMALL["r"]
    return a2, fore, a2 + fore + D6


NAMES = {"ur": "UR", "crx": "CRX", "srs": "Upper-arm roll (SRS-6)"}

if __name__ == "__main__":
    R = 0.500
    a2 = (R - D6) / 2          # elbow at the middle of J2 -> wrist (same for all)
    print(f"Reach {R*1000:.0f} mm, elbow at {a2*1000:.0f} mm, wrist axis at {(R-D6)*1000:.0f} mm, "
          f"wrist axis -> flange {D6*1000:.0f} mm, cooling {COOL}, margin target {TARGET}x\n")
    for style in ("ur", "crx", "srs"):
        parts, xw = geometry(style, R, a2)
        J = joints_for(style)
        L = loads(style, R, a2)
        mass = sum(m for m, _ in parts.values()) - PAYLOAD
        print(f"=== {NAMES[style]} | moving mass after J2 {mass:.2f} kg ===")
        print("  J2 load by part: " + ", ".join(f"{n} {G*m*x:.2f}" for n, (m, x) in parts.items()))
        print(f"  {'joint':5} {'motor':5} {'ratio':>5} {'grav':>6} {'need':>6} {'cont':>6} {'margin':>7}")
        for k in range(1, 7):
            g, need = L[k]
            c = J[k].t_cont(COOL)
            print(f"  J{k:<4} {J[k].motor.name:5} {J[k].ratio:5.0f} {g:6.2f} {need:6.2f} {c:6.2f} {c/need:6.2f}x")
        print()
    print("Reach floor (modules nearly touching, 4 mm gaps):")
    for style in ("ur", "crx", "srs"):
        a, f, r = floor(style)
        print(f"  {NAMES[style]:24} upper arm {a*1000:4.0f}  forearm(elbow->wrist) {f*1000:4.0f}  "
              f"wrist->flange {D6*1000:3.0f}  reach {r*1000:4.0f} mm")
