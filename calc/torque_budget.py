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
    kv: float            # rpm/V
    r_ll: float          # ohm, line-to-line
    p_cont: float        # W, copper loss it can hold continuously inside a printed shell
    @property
    def kt(self):        # N*m/A (approx, from KV, FOC q-axis current)
        return 60 / (2 * math.pi * self.kv)
    def i_cont(self):
        # P = 1.5 * I^2 * R_phase_equiv ; for FOC with line-line R: P ~ 1.5 * I^2 * (R_ll/2)
        return math.sqrt(self.p_cont / (1.5 * self.r_ll / 2))
    def t_cont(self):
        return self.kt * self.i_cont()
    def t_peak(self, v_bus=24.0, i_drv=3.0):
        i = min(v_bus / self.r_ll * 0.9, i_drv)  # voltage-limited by high R
        return self.kt * i

# 4015: data from DFRobot FIT1036 (same frame / hollow 7.5 mm): KV61, 7.2 ohm.
M4015 = Motor("4015 KV61", 0.145, 61, 7.2, 6.0)
# 2804: iPower GM2804 class: 5.6 ohm, ~42 g, KV ~ 150
M2804 = Motor("2804 KV150", 0.042, 150, 5.6, 2.5)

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
    def speed_dps(self, v_bus=24.0):
        return self.motor.kv * v_bus * 0.7 / self.ratio * 6   # 70% of no-load, deg/s


def budget(title, scale, joints, payload, link_kg_per_m=0.25):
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
    need = {1: 0.0, 2: t2, 3: t3, 4: t4, 5: t5, 6: t6}
    reach = math.hypot(a2 + a3 + d5 + d6, d4)  # rough horizontal reach from J1 axis
    print(f"\n=== {title} | UR3 scale {scale:.2f} | reach ~{reach*1000:.0f} mm | payload {payload*1000:.0f} g ===")
    print(f"total arm mass ~{sum(j.mass for j in J) + link2 + link3:.2f} kg  (+ base)")
    print(f"{'joint':5} {'module':22} {'ratio':>5} {'mass g':>7} {'need Nm':>8} {'cont Nm':>8} {'peak Nm':>8} {'margin':>7} {'deg/s':>6}")
    for i, j in enumerate(J, start=1):
        n = need[i]
        c = j.t_out_cont()
        m = c / n if n > 0 else float('inf')
        flag = "OK" if m >= 1.5 else ("TIGHT" if m >= 1.0 else "FAIL")
        print(f"J{i:<4} {j.name:22} {j.ratio:5.0f} {j.mass*1000:7.0f} {n:8.2f} {c:8.2f} {j.t_out_peak():8.2f} {m:6.1f}x {j.speed_dps():6.0f} {flag}")


if __name__ == "__main__":
    for m in (M4015, M2804):
        print(f"{m.name}: Kt={m.kt:.3f} Nm/A, I_cont={m.i_cont():.2f} A, T_cont={m.t_cont():.3f} Nm, T_peak@24V/3A={m.t_peak():.3f} Nm")

    L_extra = 0.130   # cycloidal (printed) + 6807 output bearing + shell + driver + MCU + encoders
    S_extra = 0.060

    # A: all six joints 4015
    A = [Joint("4015 cyc 1:20", M4015, 20, extra_mass=L_extra),
         Joint("4015 cyc 1:30", M4015, 30, extra_mass=L_extra),
         Joint("4015 cyc 1:25", M4015, 25, extra_mass=L_extra),
         Joint("4015 cyc 1:20", M4015, 20, extra_mass=L_extra),
         Joint("4015 cyc 1:20", M4015, 20, extra_mass=L_extra),
         Joint("4015 cyc 1:20", M4015, 20, extra_mass=L_extra)]
    budget("A: all-4015", 0.60, A, payload=0.150)
    budget("A: all-4015", 0.50, A, payload=0.150)

    # B: 4015 for J1-J3, 2804 for wrist
    B = [Joint("4015 cyc 1:20", M4015, 20, extra_mass=L_extra),
         Joint("4015 cyc 1:30", M4015, 30, extra_mass=L_extra),
         Joint("4015 cyc 1:25", M4015, 25, extra_mass=L_extra),
         Joint("2804 cyc 1:20", M2804, 20, extra_mass=S_extra),
         Joint("2804 cyc 1:20", M2804, 20, extra_mass=S_extra),
         Joint("2804 cyc 1:15", M2804, 15, extra_mass=S_extra)]
    budget("B: 4015 x3 + 2804 x3", 0.60, B, payload=0.200)
    budget("B: 4015 x3 + 2804 x3", 0.70, B, payload=0.200)
