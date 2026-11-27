"""Static gravity-torque budget for a UR-style 6-DOF mini arm.

Worst case: arm stretched out horizontally, gravity load only (no dynamics).
All lengths in m, masses in kg. Edit the CONFIG blocks and run:
    python3 calc/torque_budget.py
"""
from dataclasses import dataclass
import math

G = 9.81

# ---------------- Motor models ----------------
@dataclass
class Motor:
    name: str
    mass: float          # kg, motor only
    kv: float            # rpm/V (speed only)
    kt: float            # N*m per A(rms line current), vendor convention
    r_ll: float          # ohm, line-to-line ("winding resistance")
    p_cont: float        # W, copper loss allowed at standstill inside a printed shell
    t_max: float         # N*m, vendor maximum torque
    v_max: float = 24.0  # V, max phase voltage the firmware allows (sets speed)
    def i_cont(self):
        # copper loss = 3 * I_rms^2 * R_star, with R_star = R_ll / 2
        return math.sqrt(self.p_cont / (3 * self.r_ll / 2))
    def t_cont(self):
        return self.kt * self.i_cont()
    def t_peak(self):
        return self.t_max

# 4015 vendor table: KV 54, Kt 0.23 N*m/A, R_phase 5.4 (delta) -> R_ll 3.6,
# rated 0.32 N*m @ 1.4 A (~10.6 W copper loss in free air, rotor turning),
# max 0.68 N*m @ 4.9 A. Enclosed + static hold: derate copper loss to 5 W.
M4015 = Motor("4015 KV54", 0.145, 54, 0.23, 3.6, 5.0, 0.68)
# 2804 vendor table (same shop): 37 g, KV 220, Ke = Kt = 0.0434, R_ll 5.1 (phase 2.55),
# rated 0.5 A, "temperature OK below 1 A", max 2 A, rated 12 V (7.4-16 V).
# Enclosed + static hold: allow 0.7 A -> copper loss 3 * 0.7^2 * 2.55 = 3.75 W.
# Run on the 24 V bus with a firmware voltage limit of 12 V.
M2804 = Motor("2804 KV220", 0.037, 220, 0.0434, 5.1, 3.75, 0.0434 * 2.0, v_max=12.0)
# 2808 vendor table (same shop): 85 g, KV 125, star, R_ll 9.0 (phase 4.5), 7.4-36 V,
# max 3.3 A, "torque 0.1 N*m", rotor inertia 9043 g*mm^2. Kt from KV: 60/(2*pi*125) = 0.076.
# Enclosed + static hold: 4.5 W copper loss -> 0.58 A.
M2808 = Motor("2808 KV125", 0.085, 125, 0.0764, 9.0, 4.5, 0.0764 * 3.3 * 0.8, v_max=24.0)

# ---------------- Joint module models ----------------
@dataclass
class Joint:
    name: str
    motor: Motor
    ratio: float
    eff: float = 0.75     # printed cycloidal, conservative
    extra_mass: float = 0.0   # reducer + housing + electronics + bearings
    @property
    def mass(self):
        return self.motor.mass + self.extra_mass
    def t_out_cont(self):
        return self.motor.t_cont() * self.ratio * self.eff
    def t_out_peak(self):
        return self.motor.t_peak() * self.ratio * self.eff
    def speed_dps(self):
        return self.motor.kv * self.motor.v_max * 0.7 / self.ratio * 6   # 70% of no-load, deg/s


def budget(title, scale, joints, payload, link_kg_per_m=0.25, alpha=5.0):
    """alpha: joint acceleration in rad/s^2 added on top of gravity (5 rad/s^2 ~ 290 deg/s^2)."""
    # UR3 DH lengths (m), scaled
    d1, a2, a3, d4, d5, d6 = [x * scale for x in (0.1519, 0.24365, 0.21325, 0.11235, 0.08535, 0.0819)]
    J = joints
    # Horizontal reach from J2 axis to tool flange (arm stretched, wrist folded "down" worst case = straight out)
    x_j3 = a2
    x_wrist = a2 + a3              # J4 axis
    x_j5 = x_wrist                 # J5 sits on J4 offset d4 (lateral, not lever)
    x_j6 = x_wrist + d5            # worst case: wrist straight out
    x_tool = x_j6 + d6
    link2 = a2 * link_kg_per_m
    link3 = a3 * link_kg_per_m
    # J2 torque
    t2 = G * (link2 * a2 / 2 + J[2].mass * x_j3 + link3 * (a2 + a3 / 2)
              + J[3].mass * x_wrist + J[4].mass * x_j5 + J[5].mass * x_j6 + payload * x_tool)
    # J3 torque (lever from J3 axis)
    t3 = G * (link3 * a3 / 2 + J[3].mass * a3 + J[4].mass * a3 + J[5].mass * (a3 + d5) + payload * (a3 + d5 + d6))
    # J4 torque (wrist pitch): J5 on axis, J6 at d5, payload at d5+d6
    t4 = G * (J[5].mass * d5 + payload * (d5 + d6))
    # J5: payload at d6 (+ J6 output side ~ its own axis)
    t5 = G * (payload * d6 + 0.3 * J[5].mass * 0.02)
    t6 = G * payload * 0.02    # small offset payload
    # inertia about each axis (point masses, arm stretched out) -> dynamic torque
    i2 = (link2 * a2**2 / 3 + J[2].mass * x_j3**2 + link3 * (a2 + a3 / 2)**2
          + (J[3].mass + J[4].mass) * x_wrist**2 + J[5].mass * x_j6**2 + payload * x_tool**2)
    i3 = (link3 * a3**2 / 3 + (J[3].mass + J[4].mass) * a3**2 + J[5].mass * (a3 + d5)**2
          + payload * (a3 + d5 + d6)**2)
    i4 = J[5].mass * d5**2 + payload * (d5 + d6)**2
    i5 = payload * d6**2
    i1 = i2  # J1 with arm stretched out ~ same as J2 (no gravity on J1)
    inertia = {1: i1, 2: i2, 3: i3, 4: i4, 5: i5, 6: payload * 0.02**2}
    grav = {1: 0.0, 2: t2, 3: t3, 4: t4, 5: t5, 6: t6}
    need = {k: grav[k] + inertia[k] * alpha for k in grav}
    reach = math.hypot(a2 + a3 + d5 + d6, d4)  # rough horizontal reach from J1 axis
    print(f"\n=== {title} | UR3 scale {scale:.2f} | reach ~{reach*1000:.0f} mm | payload {payload*1000:.0f} g ===")
    print(f"total arm mass ~{sum(j.mass for j in J) + link2 + link3:.2f} kg  (+ base)")
    print(f"(need = gravity + {alpha} rad/s^2 acceleration; margin = cont / need)")
    print(f"{'joint':5} {'module':22} {'ratio':>5} {'mass g':>7} {'grav Nm':>8} {'need Nm':>8} {'cont Nm':>8} {'peak Nm':>8} {'margin':>7} {'deg/s':>6}")
    for i, j in enumerate(J, start=1):
        n = need[i]
        c = j.t_out_cont()
        m = c / n if n > 0 else float('inf')
        flag = "OK" if m >= 1.5 else ("TIGHT" if m >= 1.0 else "FAIL")
        print(f"J{i:<4} {j.name:22} {j.ratio:5.0f} {j.mass*1000:7.0f} {grav[i]:8.2f} {n:8.2f} {c:8.2f} {j.t_out_peak():8.2f} {m:6.1f}x {j.speed_dps():6.0f} {flag}")


if __name__ == "__main__":
    for m in (M4015, M2804, M2808):
        print(f"{m.name}: Kt={m.kt:.3f} Nm/A, I_cont={m.i_cont():.2f} A, T_cont={m.t_cont():.3f} Nm, T_peak={m.t_peak():.3f} Nm")

    L_extra = 0.130   # cycloidal (printed) + 61807 output bearings + shell + driver + MCU + encoders
    S_extra = 0.060

    def design_a(r2=30, r3=25):
        return ([Joint("4015 cyc 1:20", M4015, 20, extra_mass=L_extra),
                 Joint(f"4015 cyc 1:{r2}", M4015, r2, extra_mass=L_extra),
                 Joint(f"4015 cyc 1:{r3}", M4015, r3, extra_mass=L_extra)]
                + [Joint("4015 cyc 1:15", M4015, 15, extra_mass=L_extra)] * 3)

    # A: all six joints 4015
    budget("A: all-4015", 0.60, design_a(), payload=0.150)
    budget("A: all-4015", 0.55, design_a(), payload=0.200)

    # B: 4015 for J1-J3, 2804 for wrist
    B = [Joint("4015 cyc 1:20", M4015, 20, extra_mass=L_extra),
         Joint("4015 cyc 1:30", M4015, 30, extra_mass=L_extra),
         Joint("4015 cyc 1:25", M4015, 25, extra_mass=L_extra),
         Joint("2804 cyc 1:30", M2804, 30, extra_mass=S_extra),
         Joint("2804 cyc 1:25", M2804, 25, extra_mass=S_extra),
         Joint("2804 cyc 1:20", M2804, 20, extra_mass=S_extra)]
    budget("B: 4015 x3 + 2804 x3", 0.60, B, payload=0.200)
    budget("B: 4015 x3 + 2804 x3", 0.70, B, payload=0.200)

    # B2: 2808 wrist (24 V native, heavier)
    B2 = B[:3] + [Joint("2808 cyc 1:25", M2808, 25, extra_mass=S_extra),
                  Joint("2808 cyc 1:20", M2808, 20, extra_mass=S_extra),
                  Joint("2808 cyc 1:15", M2808, 15, extra_mass=S_extra)]
    budget("B2: 4015 x3 + 2808 x3", 0.60, B2, payload=0.200)
    # B3: 2808 at J4 only, 2804 at J5-J6
    B3 = B[:3] + [Joint("2808 cyc 1:25", M2808, 25, extra_mass=S_extra)] + B[4:]
    budget("B3: 4015 x3 + 2808 + 2804 x2", 0.60, B3, payload=0.200)
