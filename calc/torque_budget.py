"""Torque, thermal and reach budget for a 6-DOF mini cobot arm.

Two arm styles:
  ur  : UR3 proportions. J4, J5, J6 are all wrist joints at the end of the forearm.
  crx : FANUC CRX-10iA proportions. J4 rolls the forearm and sits at the elbow.
        Only J5 and J6 are at the end of the forearm.

Three cooling cases for each motor (static hold, 25 C ambient, case <= 70 C):
  closed  : motor inside a printed shell
  open    : motor can exposed to air
  open_al : motor can exposed + aluminium stator mount plate that spreads heat

Load case: arm stretched out horizontally (worst gravity) + joint acceleration.
Run:  python3 calc/torque_budget.py
"""
from dataclasses import dataclass, field
import math

G = 9.81
H_AIR = 15.0      # W/(m^2 K): natural convection (~8) + radiation from black surface (~7)
DT = 45.0         # K: case temperature rise allowed (25 C -> 70 C). 2808 max is 80 C.
COOLING = ("closed", "open", "open_al")


# ---------------------------------------------------------------- motors
@dataclass
class Motor:
    name: str
    mass: float        # kg
    kv: float          # rpm/V
    kt: float          # N*m/A (vendor convention)
    r_ll: float        # ohm, line-to-line
    t_max: float       # N*m, short time
    area: float        # m^2, outer surface of the motor
    plate_area: float  # m^2, extra surface of an aluminium mount plate
    v_max: float = 24.0

    def p_allow(self, cooling):
        ha = H_AIR * self.area
        g = {"closed": 0.6 * ha, "open": ha, "open_al": ha + H_AIR * self.plate_area}[cooling]
        return DT * g                          # W

    def i_cont(self, cooling):                 # copper loss = 3 I^2 (R_ll / 2)
        return math.sqrt(self.p_allow(cooling) / (1.5 * self.r_ll))

    def t_cont(self, cooling):
        return self.kt * self.i_cont(cooling)


def cyl_area(d, h):
    return math.pi * d * h + 2 * math.pi * (d / 2) ** 2


def disc_area(d):
    return 2 * math.pi * (d / 2) ** 2


# Vendor data (M chuang dong gong fang). See docs/4015_arm_design.md section 2.
M4015 = Motor("4015", 0.145, 54, 0.23, 3.6, 0.68, cyl_area(0.045, 0.025), disc_area(0.056))
M2808 = Motor("2808", 0.085, 125, 0.0764, 9.0, 0.0764 * 3.3 * 0.8, cyl_area(0.035, 0.020), disc_area(0.044))
# 2804: 12 V motor. On the 24 V bus the firmware limits phase voltage to 12 V (speed uses 12 V).
M2804 = Motor("2804", 0.037, 220, 0.0434, 5.1, 0.0434 * 2.0, cyl_area(0.0345, 0.015), disc_area(0.044), v_max=12.0)


@dataclass
class Joint:
    motor: Motor
    ratio: float
    extra_mass: float          # reducer, bearings, plate, electronics
    eff: float = 0.75          # printed cycloidal reducer

    @property
    def mass(self):
        return self.motor.mass + self.extra_mass

    def t_cont(self, cooling):
        return self.motor.t_cont(cooling) * self.ratio * self.eff

    def t_peak(self):
        return self.motor.t_max * self.ratio * self.eff

    def speed_dps(self):
        return self.motor.kv * self.motor.v_max * 0.7 / self.ratio * 6


def big(r):
    return Joint(M4015, r, 0.130)


def small(r):
    return Joint(M2808, r, 0.060)


def tiny(r):
    return Joint(M2804, r, 0.055)


# ---------------------------------------------------------------- arm geometry
LINK_KG_PER_M = 0.25     # printed or carbon tube
PAYLOAD = 0.200
ALPHA = 5.0              # rad/s^2 (~290 deg/s^2)
TARGET = 1.5             # required margin = continuous torque / needed torque

UR3 = dict(d1=0.1519, a2=0.24365, a3=0.21325, d4=0.11235, d5=0.08535, d6=0.0819)
CRX10 = dict(a2=0.540, a3=0.540, off=0.150, d6=0.160)   # CRX-10iA; reach 1249 mm
J4_FROM_ELBOW = 0.060    # m: CRX style, centre of the J4 module after the J3 axis


@dataclass
class Arm:
    style: str
    scale: float
    joints: list
    loads: dict = field(default_factory=dict)    # joint -> (gravity N*m, inertia kg m^2)
    reach: float = 0.0
    mass: float = 0.0


def build(style, scale, joints):
    J = {i + 1: j for i, j in enumerate(joints)}
    p = PAYLOAD
    arm = Arm(style, scale, joints)
    if style == "ur":
        k = {n: v * scale for n, v in UR3.items()}
        a2, a3, d5, d6 = k["a2"], k["a3"], k["d5"], k["d6"]
        # point masses along the stretched arm, x measured from the J2 axis
        pts2 = [(a2 * LINK_KG_PER_M, a2 / 2), (J[3].mass, a2), (a3 * LINK_KG_PER_M, a2 + a3 / 2),
                (J[4].mass + J[5].mass, a2 + a3), (J[6].mass, a2 + a3 + d5), (p, a2 + a3 + d5 + d6)]
        pts3 = [(m, x - a2) for m, x in pts2[2:]]
        pts4 = [(J[6].mass, d5), (p, d5 + d6)]
        pts5 = [(p, d6), (J[6].mass, 0.02)]
        arm.reach = math.hypot(a2 + a3 + d5 + d6, k["d4"])
        arm.mass = sum(j.mass for j in joints) + (a2 + a3) * LINK_KG_PER_M
    else:
        k = {n: v * scale for n, v in CRX10.items()}
        a2, a3, off, d6 = k["a2"], k["a3"], k["off"], k["d6"]
        pts2 = [(a2 * LINK_KG_PER_M, a2 / 2), (J[3].mass, a2), (J[4].mass, a2 + J4_FROM_ELBOW),
                (a3 * LINK_KG_PER_M, a2 + a3 / 2), (J[5].mass, a2 + a3),
                (J[6].mass, a2 + a3 + 0.6 * d6), (p, a2 + a3 + d6)]
        pts3 = [(m, x - a2) for m, x in pts2[2:]]
        # J4 rolls the forearm: load = masses after J4 times their offset from the forearm axis
        pts4 = [(J[5].mass + J[6].mass + p, off), (J[6].mass, 0.6 * d6), (p, d6)]
        pts5 = [(J[6].mass, 0.6 * d6), (p, d6)]
        arm.reach = a2 + a3 + d6
        arm.mass = sum(j.mass for j in joints) + (a2 + a3) * LINK_KG_PER_M

    def load(pts):
        return G * sum(m * x for m, x in pts), sum(m * x * x for m, x in pts)

    arm.loads = {2: load(pts2), 3: load(pts3), 4: load(pts4), 5: load(pts5),
                 6: (G * p * 0.02, p * 0.02 ** 2)}
    arm.loads[1] = (0.0, arm.loads[2][1])
    return arm


def margins(arm, cooling):
    out = {}
    for i, j in enumerate(arm.joints, start=1):
        grav, inertia = arm.loads[i]
        need = grav + inertia * ALPHA
        out[i] = (grav, need, j.t_cont(cooling), j.t_cont(cooling) / need)
    return out


def max_scale(style, joints, cooling, lo=0.1, hi=1.5):
    for _ in range(40):
        mid = (lo + hi) / 2
        ok = min(m[3] for m in margins(build(style, mid, joints), cooling).values()) >= TARGET
        lo, hi = (mid, hi) if ok else (lo, mid)
    return lo


def report(title, style, scale, joints, cooling):
    arm = build(style, scale, joints)
    print(f"\n=== {title} | {style} scale {scale:.3f} | reach {arm.reach*1000:.0f} mm | "
          f"payload {PAYLOAD*1000:.0f} g | cooling {cooling} | arm {arm.mass:.2f} kg ===")
    print(f"{'joint':5} {'motor':5} {'ratio':>5} {'mass g':>7} {'grav Nm':>8} {'need Nm':>8} "
          f"{'cont Nm':>8} {'peak Nm':>8} {'margin':>7} {'deg/s':>6}")
    for i, (grav, need, cont, m) in margins(arm, cooling).items():
        j = joints[i - 1]
        print(f"J{i:<4} {j.motor.name:5} {j.ratio:5.0f} {j.mass*1000:7.0f} {grav:8.2f} {need:8.2f} "
              f"{cont:8.2f} {j.t_peak():8.2f} {m:6.1f}x {j.speed_dps():6.0f}")


UR_B2 = [big(20), big(30), big(25), small(25), small(20), small(15)]
CRX_B2 = [big(20), big(30), big(25), small(30), small(25), small(15)]
# mixed wrist: motor chosen per joint load
UR_MIX = [big(20), big(30), big(25), small(25), tiny(25), tiny(15)]
CRX_MIX = [big(20), big(30), big(25), small(30), tiny(25), tiny(15)]

if __name__ == "__main__":
    print("Motor continuous torque (static hold) by cooling case:")
    for m in (M4015, M2808, M2804):
        row = ", ".join(f"{c}: {m.p_allow(c):.1f} W -> {m.i_cont(c):.2f} A -> {m.t_cont(c):.3f} N*m"
                        for c in COOLING)
        print(f"  {m.name}: {row}")

    print(f"\nLongest arm with all margins >= {TARGET}x (payload {PAYLOAD*1000:.0f} g, "
          f"{ALPHA} rad/s^2):")
    print(f"{'style':6} {'cooling':8} {'scale':>6} {'reach mm':>9} {'upper arm':>10} {'forearm':>8}")
    for style, joints, base in (("ur", UR_B2, UR3), ("crx", CRX_B2, CRX10),
                                ("ur", UR_MIX, UR3), ("crx", CRX_MIX, CRX10)):
        print(f"  wrist {'+'.join(j.motor.name for j in joints[3:])}")
        for c in COOLING:
            s = max_scale(style, joints, c)
            arm = build(style, s, joints)
            print(f"{style:6} {c:8} {s:6.3f} {arm.reach*1000:9.0f} {base['a2']*s*1000:10.0f} "
                  f"{base['a3']*s*1000:8.0f}")

    for name, style, joints in (("UR 2808 wrist", "ur", UR_B2), ("CRX 2808 wrist", "crx", CRX_B2),
                                ("UR mixed wrist", "ur", UR_MIX), ("CRX mixed wrist", "crx", CRX_MIX)):
        s = max_scale(style, joints, "open_al")
        report(name + " at max reach", style, s, joints, "open_al")
