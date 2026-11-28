# Mini UR-style cobot arm, 4015 + 2808 BLDC joints — design study v0.5

Status: concept study. No CAD yet.
Motor data is vendor data (M创动工坊). Reducer, mass and thermal numbers are estimates until you test a joint.
Writing style: ASD-STE100 (Simplified Technical English) where possible.

---

## 1. Decisions and result

| Item | Decision |
|---|---|
| Arm style | UR (UR3 proportions). The CRX style was examined and rejected (section 4). |
| J1–J3 motor | 4015 (KV 54) + MT6701 + SimpleFOC mini V2, ¥128 per kit |
| J4–J6 motor | 2808 (KV 125) + MT6701 + SimpleFOC mini V2, ¥83 per kit |
| Reducer | 3D-printed cycloidal, 1:15 to 1:30 (J2 can go to 1:40 if necessary) |
| Cooling | Motor can **open to the air** + **aluminium stator mount plate** (section 3) |
| Torque margin target | **1.5×** on all joints (gravity + 5 rad/s² acceleration) |
| Size | **0.8 × UR3 → ≈ 500 mm reach**, payload 200 g |
| Bus | 24 V, GND, CAN-H, CAN-L. One MCU in each joint |
| Cables | Outside the joints, in service loops. Hollow-bore routing is a future item (section 2.6) |

| Result (0.8 scale) | Value |
|---|---|
| Reach (J1 axis to flange) | ≈ 507 mm |
| Payload | 200 g |
| Arm mass (without base) | ≈ 1.35 kg |
| Lowest margin | J2: 1.6× |
| Max joint speed | ≈ 180°/s (J2) to ≈ 840°/s (J6) |
| Cost (estimate) | ≈ ¥1 290 |

Important: J2 is sensitive to the real 4015 torque constant. If the bench test gives Kt = 0.177 N·m/A (from KV) and not 0.23 (vendor), the J2 margin decreases to 1.2×. Then use a 1:40 reducer at J2 (margin ≈ 1.6×, speed ≈ 135°/s).

---

## 2. Motors

### 2.1 Data (vendor tables)

| Item | 4015 (J1–J3) | 2808 (J4–J6) |
|---|---|---|
| Size | Ø45 × 25 mm (26.5 with magnet) | Ø35 × 20 mm (24 with magnet) |
| Mass | 145 g | 85 g (zinc alloy housing) |
| Slots / poles | 24N22P, 11 pole pairs | 7 pole pairs |
| Winding | Delta | Star |
| Resistance | 5.4 Ω phase, 3.6 Ω line | 4.5 Ω phase, 9.0 Ω line |
| Inductance | 1.3 mH | 3.4 mH line |
| KV | 54 rpm/V | 125 rpm/V |
| Torque constant | 0.23 N·m/A (vendor), 0.177 from KV | ≈ 0.076 N·m/A (from KV) |
| Voltage | 12–36 V, 24 V rated | 7.4–36 V |
| Rated / max current | 1.4 A / 4.9 A | – / 3.3 A |
| Rated / max torque | 0.32 / 0.68 N·m | "0.1 N·m" / ≈ 0.20 N·m |
| Operating temperature | −40 to +100 °C | −40 to +80 °C |
| Hollow bore | 7.5 mm | 4.5 mm (shaft Ø6) |
| Bearings | 2 × 6800ZZ | 2 × 686Z |
| Encoder magnet | ring Ø10 × Ø5.5 × 2.5 | ring ≈ Ø9.5 × Ø4.5, 2.5 high |
| Rotor holes | 4 × M2.5 on Ø15 and Ø19, **3 mm deep max** | 4 × M3 on Ø25 and Ø16, **2.6 mm deep max** |
| Stator holes | 4 × M2.5 on Ø26 and Ø39, **3 mm deep max** | 4 × M3 on Ø25, 2 × M2, **2.6 mm deep max** |
| Rotor inertia | not given | 9043 g·mm² |
| Kit price | ¥128 | ¥83 |

Notes:
- 4015: 0.68 N·m / 4.9 A = 0.14 N·m/A. The torque is not linear near stall (saturation).
- 2808: the vendor value "0.1 N·m" needs ≈ 1.3 A. This gives ≈ 23 W copper loss. Thus it is a short-time value.
- The 2804 (¥59 kit) was examined and rejected: it is a 12 V motor, thus on the 24 V bus a firmware fault can burn it.

### 2.2 Good points

1. Same shop, same encoder board (round MT6701), same driver, same firmware. Only the motor parameters change.
2. Both motors run directly on the 24 V bus.
3. The currents are low (≤ 1.2 A continuous). The SimpleFOC mini V2 (3 A continuous) stays cold.
4. You do not need current sensing for v1. Voltage-mode FOC is sufficient, because current ≈ voltage / resistance at low speed.

### 2.3 Problems and risks

1. **Short screw threads.** 4015: 3 mm max. 2808: 2.6 mm max. A long screw can touch the winding. Screw length = part thickness + thread depth − 0.4 mm.
2. **The driver has no MCU.** Add one MCU for each joint (section 6).
3. **Peak torque is higher than a printed reducer can hold.** The 4015 at 1:30 can make ≈ 15 N·m at the output. A printed Ø56 reducer can fail at ≈ 4–6 N·m. Limit the current in the firmware.
4. **The driver board (27 × 27 mm, 38 mm diagonal) is larger than the 2808 (Ø35).** The small joint must be ≥ Ø44 mm.
5. **The rotor can turns at motor speed.** In an open joint (section 3), it is exposed. The torque is low, but keep hair, fingers and cables away from it.
6. **4015 torque constant is not certain** (0.23 or 0.177 N·m/A). Measure it first.

### 2.4 Firmware limits

| Limit | 4015 | 2808 |
|---|---|---|
| `driver.voltage_power_supply` | 24 V | 24 V |
| Continuous current (open + Al plate) | 1.2 A | 0.6 A |
| Peak current (seconds) | 3 A | 2.5 A |
| Peak current at J2 / J3 (reducer protection) | set from the reducer break test | – |

### 2.5 Encoder board

Use the round **MT6701** board (Ø31) on all joints. Supply it with 3.3 V. For SSI or ABZ, open the "IIC" solder bridge.

### 2.6 Cables through the hollow bore — future item

Not possible with the vendor encoder board:
1. The magnet bore ends ≈ 1–2 mm from the encoder chip, on the axis. A 3 mm wire bundle needs ≈ 9 mm to turn 90°.
2. The bore turns at motor speed. A cable needs a stationary PTFE sleeve, and the sleeve must be attached on the axis, where the chip is.

To make it possible later: custom encoder PCB with a Ø6 center hole, an off-axis angle sensor with a calibration table, and a stationary PTFE tube (OD 5 / ID 4 for the 4015, OD 4 / ID 3 for the 2808).
**v1 parts must be ready for this:** keep a Ø6 center hole in the cam and the output flange, and keep space in the back cap.

---

## 3. Cooling — open joint and aluminium plate

### 3.1 How the heat goes out

In an outer-rotor motor, the heat comes from the winding on the **stator**, which is **inside** the rotor. The heat has two paths:
1. Stator → air gap → rotor can → air. This path is weak when the motor holds still.
2. Stator → stator base → **mount plate** → air. This path is good if the plate conducts heat (aluminium). It is almost zero if the plate is printed plastic.

### 3.2 Model

- Surface heat transfer: h ≈ 15 W/(m²·K) (natural convection ≈ 8 + radiation from a black surface ≈ 7).
- Allowed temperature rise: 45 K (25 °C air → 70 °C motor case). The 2808 maximum is 80 °C.
- Closed shell: 60 % of the open value.
- Aluminium plate: 2 mm, same diameter as the joint (Ø56 / Ø44), with thermal paste on the stator base.

| Cooling case | 4015 heat / current / torque | 2808 heat / current / torque |
|---|---|---|
| Closed in a printed shell | 2.7 W / 0.71 A / 0.16 N·m | 1.7 W / 0.35 A / 0.027 N·m |
| Open to the air | 4.5 W / 0.92 A / 0.21 N·m | 2.8 W / 0.45 A / 0.035 N·m |
| **Open + aluminium plate** | **7.9 W / 1.21 A / 0.28 N·m** | **4.8 W / 0.60 A / 0.046 N·m** |

**Answer: yes, an open joint helps.** Open increases the continuous torque by ≈ 30 % compared with a closed shell. The aluminium plate adds ≈ 30 % more. Thus open + aluminium plate gives ≈ 1.7× the torque of a closed joint.

Note: v0.4 of this study used 5 W (4015) and 4.5 W (2808) for a "closed" joint. That was too optimistic. Those values are near the "open" and "open + plate" values in this model.

This model is a first estimate (±30 %). The bench test (section 9) gives the real value.

### 3.3 Design rules for cooling

1. Do not put a shell around the motor can. Cover only the reducer and the electronics.
2. Make the stator mount plate from aluminium (2 mm, 6061, laser cut or CNC). Put thermal paste between the stator base and the plate.
3. Connect the plate to the aluminium or printed joint frame. If the joint frame is an aluminium tube, the cooling is better again.
4. Put the driver board on the other side of the plate. Then the plate also cools the driver.

---

## 4. Arm style: UR or CRX

### 4.1 Geometry

| | UR3 | FANUC CRX-10iA |
|---|---|---|
| Upper arm | 243.65 mm | 540 mm |
| Forearm | 213.25 mm | 540 mm |
| Wrist | J4, J5, J6 at the forearm end. Offsets d4 112, d5 85, d6 82 mm | J4 rolls the forearm and sits at the elbow. J5 at the forearm end. Offset 150 mm, flange 160 mm |
| Reach | 500 mm | 1249 mm |

### 4.2 Result (all margins ≥ 1.5×, payload 200 g, same motors)

| Style | Closed | Open | **Open + Al plate** |
|---|---|---|---|
| UR, max reach | 336 mm (0.53 scale) | 419 mm (0.66 scale) | **527 mm (0.83 scale)** |
| CRX, max reach (J4 at 1:30) | 314 mm | 393 mm | 497 mm (0.40 scale) |

At the same horizontal distance J2 → tool (470 mm), the J2 load is:
- UR: 3.12 N·m gravity, 3.70 N·m with acceleration.
- CRX: 3.27 N·m gravity, 3.89 N·m with acceleration.

**Answer: the CRX style does not give more torque margin or more reach.**
- Good: J4 moves to the elbow, near J2. This decreases the J2 load.
- Bad: the CRX wrist is short. Thus J5, J6 and the payload are at the far end of the arm. This increases the J2 load more.
- The CRX J4 (forearm roll) also holds the 150 mm wrist offset. It needs 1:30.

### 4.3 "Swing under the shoulder"

This is a workspace feature, not a torque feature. The upper arm is offset to the side of the J1 column. Thus J2 can turn ±180° and the arm can go behind and under the shoulder.
- The UR layout can also do this. The shoulder offset (d4) already puts the upper arm to the side of the base.
- Condition 1: J2 and J3 need a range of more than ±170°. Then the outside cable loop must be longer, or you must use the hollow bore (section 2.6).
- Condition 2: the base must be higher than the arm thickness, or the arm must be on the table edge.

**Decision:** keep the UR style. Design the shoulder offset and the base so that J2 can turn ±180° later.

---

## 4b. Layout candidates after the UR style was removed

The UR style is eliminated. Two candidates remain (500 mm reach to tool0, slim joints, J4 next to the elbow):

| | In-line, B601-style | CRX draft |
|---|---|---|
| Upper arm / forearm | 215 / 197 mm (+45 mm forearm dogleg) | 247 / 196 mm |
| J2 gravity load | 3.39 N·m | 3.49 N·m |
| J2 margin at 1:30 | 1.54× | 1.49× (use 1:31) |
| J4 need | 0.25 N·m (1:25) | 0.43 N·m (1:30) |
| Swing-under | No | Yes |
| Flat fold | Forearm on top of the upper arm (zero pose) | Side by side |
| Wrist | Spherical, closed-form IK | Offset |

The in-line geometry follows the Seeed reBot Arm B601-DM URDF (Seeed-Projects/reBot-DevArm): straight upper arm, 54 mm dogleg in the forearm, folded-flat zero pose, forearm = 0.92 × upper arm. Here J4 is a forearm roll next to the elbow, not a wrist pitch.

Drawing and details: `docs/inline_vs_crx.html` (from `calc/inline_layout.py`). Sections 4, 5 and the UR3-based numbers below are kept for history.

## 5. Arm layout (UR3 × 0.8)

| DH | UR3 (mm) | **0.8 scale (mm)** |
|---|---|---|
| d1 (base height) | 151.9 | 122 |
| a2 (upper arm) | 243.65 | 195 |
| a3 (forearm) | 213.25 | 171 |
| d4 (shoulder offset) | 112.35 | 90 |
| d5 (wrist 1 – wrist 2) | 85.35 | 68 |
| d6 (wrist 2 – flange) | 81.9 | 66 |
| Reach | 500 | ≈ 507 |

d4, d5 and d6 come from the joint lengths. Adjust them when the CAD is done.

### 5.1 Torque budget (0.8 scale, open + aluminium plate)

Calculation: `calc/torque_budget.py`. Load: arm stretched out horizontally + 5 rad/s² acceleration. Reducer efficiency 0.75.

| Joint | Motor | Ratio | Module mass | Gravity | Needed | Continuous | Peak | Margin | Max speed |
|---|---|---|---|---|---|---|---|---|---|
| J1 base | 4015 | 1:20 | 275 g | – | 0.65 N·m | 4.2 N·m | 10 N·m | 6.4× | 270°/s |
| J2 shoulder | 4015 | 1:30 | 275 g | 3.33 N·m | 3.98 N·m | 6.2 N·m | 15 N·m | **1.6×** | 180°/s |
| J3 elbow | 4015 | 1:25 | 275 g | 1.46 N·m | 1.64 N·m | 5.2 N·m | 13 N·m | 3.2× | 220°/s |
| J4 wrist 1 | 2808 | 1:25 | 145 g | 0.36 N·m | 0.38 N·m | 0.86 N·m | 3.8 N·m | 2.3× | 500°/s |
| J5 wrist 2 | 2808 | 1:20 | 145 g | 0.16 N·m | 0.16 N·m | 0.69 N·m | 3.0 N·m | 4.2× | 630°/s |
| J6 wrist 3 | 2808 | 1:15 | 145 g | 0.04 N·m | 0.04 N·m | 0.51 N·m | 2.3 N·m | 13× | 840°/s |

Sensitivity:
- Open joint without the aluminium plate: J2 margin 1.2×. **The aluminium plate is necessary at 0.8 scale.**
- 4015 Kt = 0.177 N·m/A: J2 margin 1.2×. Use 1:40 at J2.
- The J2 gravity load at 0.8 scale (3.3 N·m) is near the strength limit of a printed reducer (≈ 4–6 N·m). Test the J2 reducer to failure before you freeze the scale.

---

## 6. Joint modules

### 6.1 Large joint (4015) — stack from output side to back

```
 output flange (bolts to next link), Ø6 center hole   ─┐
 2 × 61807 bearing (35×47×7), back to back              │ reducer ≈ 22 mm
 2 cycloid discs (180° out of phase)                   │
 eccentric cam (bolts to rotor: 4×M2.5 on Ø19)        ─┘
 4015 motor, can OPEN to the air                       ── 25 mm
 aluminium stator plate, 2 mm (4×M2.5 on Ø26)          ── 2 mm
 MT6701 board on standoffs, magnet gap ≈ 1 mm          ── 6 mm
 SimpleFOC mini V2 (27×27), on the plate side          ── 8 mm
 MCU + CAN transceiver                                 ── 8 mm
 back cover with 2 bus connectors (in / out), vented   ── 3 mm
                                                        ≈ 75 mm long, Ø56 mm
```

### 6.2 Small joint (2808) — stack from output side to back

```
 output flange, Ø6 center hole                         ─┐
 2 × 61804 bearing (20×32×7), back to back              │ reducer ≈ 16 mm
 2 cycloid discs                                        │
 eccentric cam (bolts to rotor: 4×M3 on Ø16)           ─┘
 2808 motor, can OPEN to the air                       ── 20 mm
 aluminium stator plate, 2 mm (4×M3 on Ø25)            ── 2 mm
 MT6701 board (Ø31), magnet gap ≈ 1 mm                 ── 5 mm
 SimpleFOC mini V2 (27×27)                             ── 8 mm
 MCU + CAN transceiver                                 ── 8 mm
 back cover, vented                                    ── 2 mm
                                                        ≈ 61 mm long, Ø44 mm
```

### 6.3 Cycloidal reducer parameters

| Parameter | Large joint (4015) | Small joint (2808) |
|---|---|---|
| Ratio | J1 1:20, J2 1:30 (1:40 reserve), J3 1:25 | J4 1:25, J5 1:20, J6 1:15 |
| Ring pins | ratio + 1 × Ø3 × 12 mm dowel pins | ratio + 1 × Ø2 × 8 mm dowel pins |
| Ring pin circle | Ø48 mm | Ø36 mm |
| Eccentricity | 0.8 – 1.0 mm (0.6 – 0.8 at 1:30 and 1:40) | 0.5 – 0.7 mm |
| Disc bearing | 6803 (17 × 26 × 5) | 6801 (12 × 21 × 5) |
| Output pins | 6 – 8 × Ø3 + Ø5 sleeves | 6 × Ø2 + Ø4 sleeves |
| Output bearing | 2 × 61807 (35 × 47 × 7) | 2 × 61804 (20 × 32 × 7) |
| Disc material | J1, J2: laser-cut steel. J3: CNC 7075, hard anodised | MJF PA12 |
| Reducer length above rotor | 32.5 mm (2 output bearings) | 30 mm |
| Full drawing | `docs/gearbox.html` (generated by `calc/gearbox_drawing.py`) | same |

The ratio is equal to the number of disc lobes. Use two discs 180° out of phase.
1:40 on Ø48 gives 41 pins at 3.7 mm pitch. This is sufficient for Ø3 pins with a small eccentricity (≈ 0.6 mm).

### 6.3b Slim version (selected)

The gearbox diameter is the motor diameter + 1 mm. Drawing and checks: `docs/gearbox.html` (from `calc/gearbox_drawing.py`).

| Parameter | Large joint (4015, J2 1:32) | Small joint (2808, J4 1:30) |
|---|---|---|
| Gearbox OD | Ø46 (motor Ø45) | Ø36 (motor Ø35) |
| Ring pins | 33 × Ø2.5 on Ø40 | 31 × Ø2 on Ø31 |
| Eccentricity | 0.45 mm | 0.35 mm |
| Discs | 2 × 4 mm, on 6702 (15×21×4) | 2 × 4 mm, on 6700 (10×15×4) |
| Output pins | 8 × Ø2.5 on Ø29 | 6 × Ø2 on Ø21.6 |
| Output bearing | 1 × RB2008 crossed roller (20×36×8) | 1 × IKO CRBT155A crossed roller (15×26×5) |
| Bearing fallback (cheaper) | 2 × 6706 (30×37×4) | 2 × 6704 (20×27×4) |
| Reducer length above the rotor | 23.5 mm | 20 mm |
| Joint length (with electronics) | ≈ 76 mm | ≈ 65 mm |
| Plate → pin ring | Link bracket on one side | Link bracket on one side |
| Disc contact pressure at hold (steel / PA12) | 355 / 49 MPa | 145 / 20 MPa |

The rotor turns between the stator plate and the fixed pin ring. Thus a load path must go past the rotor. In the slim version, the link bracket does this on one side. The rotor stays open to the air.
The crossed-roller bearings are a price risk (a THK RB2008 is ≈ US$90). Ask for the price of Chinese RB2008 and CRBT155A copies. If they are too expensive, use the deep-groove pairs.

### 6.3a Reducer type and sourcing (decision)

**Type: cycloidal on all joints.**

| Type | Good | Bad | Decision |
|---|---|---|---|
| **Cycloidal (printed disc, steel pins)** | 1:15–1:40 in one stage and ≈ 22 mm length. Steel pins and bearings carry the contact, so the plastic sees rolling, not sliding. Many lobes share the load. | Needs an accurate disc and an eccentric bearing. | **Selected** |
| Planetary, 2 stages | Easy to print. | 2 stages for 1:30: longer, more backlash (printed: ≈ 0.5–1°). | No |
| Split-ring compound planetary | 1:30–1:100 in one stage. | Printed versions report ≈ 1–3° backlash. Sliding teeth wear. | No |
| Strain wave, printed | Very high ratio, small. | The flexspline must flex every cycle. Printed flexsplines fail early. Minimum ratio ≈ 1:30. | No |
| Strain wave, bought (size 8 / 11) | Metal, low backlash, ready to use. | ≈ US$85–180 each from Chinese sellers. Six = ¥4 000–8 000. Lowest ratio 1:30. | J2 fallback only |
| Planetary gearhead, bought (32 mm, metal) | Cheap, metal, 4–6.5 N·m continuous (catalogue values). | Made for a shaft motor: needs a sun-gear adapter on the rotor. Adds ≈ 40 mm length. Backlash ≈ 1°. Blocks the hollow bore. | J2 fallback only |

**Manufacturing process for each part:**

| Part | Process | Why |
|---|---|---|
| Cycloid discs J1, J2 | **Laser-cut steel, 5 mm** | Contact pressure at J2 is ≈ 260 MPa in metal and ≈ 36 MPa in PA12. PA12 creeps at that load near a 70 °C motor. Mass at the base is not important. |
| Cycloid discs J3 | **CNC 7075 aluminium, hard anodised** | Strong enough (≈ 190 MPa), and 50 g lighter than steel at the elbow. |
| Cycloid discs J4–J6, eccentric cams | **MJF PA12** (JLC3DP, ≈ US$0.28/g) | Low load at the wrist (≈ 19 MPa). Light. |
| Ring-pin housing, output flange | MJF PA12, or FDM PA-CF | The steel pins carry the load. The housing only holds them. |
| Ring pins, output pins | Steel dowel pins (bought) | Hard rolling surface, ¥0.1–0.3 each. |
| Motor plate | Aluminium, laser cut | Cooling (section 3). |
| Prototype of all printed parts | FDM PA-CF or PETG | Check the fit first. Cost ≈ ¥5 per joint. |

**Do not use:**
- **PLA** near the motor. It softens at ≈ 55 °C, and the motor case can reach 70 °C.
- **Standard SLA resin** for discs. It is accurate, but it is brittle and creeps under a constant load. Most standard resins soften at ≈ 50–60 °C. An engineering resin with heat deflection ≥ 80 °C is acceptable for a test.
- **SLM metal printing** for discs. The surface is rough and needs machining. Steel is 8× heavier than PA12. The minimum order is higher (from US$8 per part).

**Accuracy:** MJF tolerance is approximately ±0.2–0.3 mm. This is large compared with a 0.6–1.0 mm eccentricity. To control backlash:
1. Make the disc lobes 0.1 mm oversize, then fit by test (order 2 sizes).
2. Put the steel output pins in steel or bronze sleeves, not directly in the plastic.
3. Ream the pin holes in the housing to size.

**Cost estimate for printed reducer parts (MJF):**
- Large joint: ≈ 45 g → ≈ ¥90 (discs and cam only: ≈ 15 g → ≈ ¥30).
- Small joint: ≈ 25 g → ≈ ¥50.
- Recommended mix: MJF for discs and cams, FDM PA-CF for housings → ≈ ¥150 for the full arm.

**J2 fallback** (if the printed J2 reducer breaks below ≈ 6 N·m in the test):
1. MJF PA12 with glass fibre (PA12-GF), or a wider disc stack (3 discs).
2. A bought 32 mm metal planetary gearhead (≈ 1:27), with a sun-gear adapter on the 4015 rotor.
3. A bought size-11 strain wave gear at 1:30 (only for J2).

**Off-the-shelf geared motors (checked, not selected):** the SteadyWin GIM3505-8 (8:1 planetary, 84 g, 0.65 N·m rated, ≈ US$56) is strong enough for a wrist joint. But it costs ≈ 5× a 2808 kit. The GIM4305-10 (≈ 1 N·m rated) is not strong enough for J2 or J3.

### 6.4 Base

J1 holds the moment of the full arm (≈ 4 N·m at 0.8 scale). Put a large bearing under the J1 output flange, for example 6812 (60 × 78 × 10). Make the base heavy, or bolt it to the table. Make the base high enough for a future ±180° J2 range (section 4.3).

---

## 7. Electronics

### 7.1 Node in each joint

| Part | Example | Size | Note |
|---|---|---|---|
| MCU | ESP32-C3 SuperMini | 22.5 × 18 mm | Has CAN (TWAI). SimpleFOC uses LEDC PWM on the C3 |
| CAN transceiver | SN65HVD230 module | ≈ 20 × 15 mm | 3.3 V part |
| Driver | SimpleFOC mini V2 (DRV8316) | 27 × 27 mm | Supply the MCU from its 3.3 V buck output |
| Encoder | Round MT6701 board (SSI) | Ø31 | Same on all joints |

Better for v2: STM32G431 (FDCAN, 170 MHz, FPU) on one custom round PCB with the driver, the CAN transceiver and the encoder chip.

### 7.2 Bus and power

- Supply: 24 V, 5 A. Hold current: ≤ 1.2 A per 4015 joint, ≤ 0.6 A per 2808 joint.
- Bus: 4 wires: 24 V, GND, CAN-H, CAN-L. 24 AWG silicone for power, 26 AWG for CAN.
- 120 Ω termination at the base and at J6.
- Host: a PC with a USB-CAN adapter, or one more ESP32 as the CAN master.
- Fuse and emergency-stop switch on the 24 V line.

---

## 8. Joint absolute position

**v1 — index and homing (≈ ¥2 per joint).** A magnet in the rim of the output flange and a digital Hall switch (DRV5032) in the frame. At power-on, each joint turns slowly to the Hall switch. Keep the last angle in flash to select the shortest direction. Home J2 and J3 first, with low current.

**v2 — absolute angle at power-on.** Gear teeth on the output flange rim (z = 91, m 0.5), a z = 13 pinion with a magnet and a second MT6701. The pair (motor angle, pinion angle) gives the absolute angle (vernier method), if the reducer ratio has no common factor with 7. All ratios in section 6.3 are correct. Large joints only.

---

## 9. Bill of materials (estimate)

| Part | Qty | Unit ¥ | Total ¥ |
|---|---|---|---|
| 4015 + MT6701 + SimpleFOC mini V2 kit | 3 | 128 | 384 |
| 2808 + MT6701 + SimpleFOC mini V2 kit | 3 | 83 | 249 |
| ESP32-C3 SuperMini | 6 | ≈ 12 | ≈ 72 |
| SN65HVD230 CAN module | 6 | ≈ 5 | ≈ 30 |
| Aluminium stator plates, 2 mm 6061 (laser cut) | 6 | ≈ 10 | ≈ 60 |
| 61807 bearing (large joints) | 6 | ≈ 6 | ≈ 36 |
| 61804 bearing (small joints) | 6 | ≈ 4 | ≈ 24 |
| 6803 / 6801 bearing (discs) | 6 + 6 | ≈ 3 | ≈ 36 |
| 6812 bearing (base) | 1 | ≈ 15 | ≈ 15 |
| Dowel pins Ø3 and Ø2 | 1 set | ≈ 30 | ≈ 30 |
| M2.5 / M3 screw set (many lengths) | 1 set | ≈ 30 | ≈ 30 |
| Hall switches + small magnets | 6 | ≈ 2 | ≈ 12 |
| Silicone wire + connectors | 1 set | ≈ 40 | ≈ 40 |
| 24 V 5 A power supply + fuse + E-stop | 1 | ≈ 70 | ≈ 70 |
| USB-CAN adapter | 1 | ≈ 50 | ≈ 50 |
| Thermal paste | 1 | ≈ 10 | ≈ 10 |
| Filament (PETG + PA-CF) | ≈ 1 kg | ≈ 150 | ≈ 150 |
| MJF PA12 discs and cams (JLC3DP) | 6 joints | ≈ 25 | ≈ 150 |
| **Total** | | | **≈ ¥1 450** |

---

## 10. Next steps

1. Buy one 4015 kit and one 2808 kit.
2. Bench test of each motor, before you install a reducer:
   - Measure Kt with a lever arm and a kitchen scale.
   - Hold at the continuous current (1.2 A / 0.6 A) for 20 minutes on an aluminium plate, open to the air. Measure the case temperature. The limit is 70 °C. Do it also without the plate.
3. Put the measured Kt and heat values in `calc/torque_budget.py`.
4. Build one J2 joint (4015, 1:30) and one J4 joint (2808, 1:25). Measure the backlash, the efficiency, and the torque at which the reducer slips or breaks.
5. Freeze the scale (target 0.8) and the J2 ratio (1:30 or 1:40).
6. Make the CAD for all joints, links and the base.

## 11. Sources

- 4015 and 2808 data: vendor (M创动工坊) Taobao listing tables, supplied by the user.
- CRX-10iA reach 1249 mm: https://fanucamerica.com/products/robot/crx-10ia
- CRX-10iA/L parameters (710 / 540 / 150 / 160 mm): https://arxiv.org/pdf/2211.05737 and https://github.com/underautomation/Fanuc.NET. CRX-10iA upper arm 540 mm: assumed from the 1249 mm reach (540 + 540 + 160 ≈ 1240).
- JLC3DP material prices (MJF PA12 ≈ $0.275/g, SLM 316L ≈ $0.21/g): https://jlc3dp.com/news/drastic-material-price-cuts-and-adjusted-post-processing-service-fees
- Mini strain wave prices: https://www.aliexpress.com/i/3256806327932044.html , https://www.ebay.com/itm/306366300699
- 32 mm metal planetary gearhead (6.5 N·m continuous): https://www.zwgearbox.com/metal-planetary-gearbox/32mm-metal-planetary-gearbox
- SteadyWin GIM3505-8: https://openelab.io/products/steadywin-gim3505-8-planetary-gear-motor
- Printed reducer comparison: https://howtomechatronics.com/how-it-works/what-is-the-best-3d-printed-drive-for-your-next-robotic-project/
- DRV8316C: https://ti.com/product/DRV8316C
- SimpleFOC on ESP32-C3 (LEDC, MT6701): https://docs.espressif.com/projects/esp-iot-solution/en/latest/motor/foc/esp_simplefoc.html
- Printed cycloidal arm with SimpleFOC (SOMA): https://www.pcbway.com/project/sponsor/SOMA_a_desk_robot_arm_with_printed_cycloidal_joints_88f01946.html
