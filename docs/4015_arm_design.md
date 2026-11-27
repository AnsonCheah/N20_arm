# Mini UR-style arm with 4015 + 2804 BLDC joints — design study v0.3

Status: concept study. Selected layout: **Design B** (4015 for J1–J3, 2804 for J4–J6).
Motor data is vendor data (M创动工坊). Reducer, mass and thermal numbers are estimates until you test a joint.
Writing style: ASD-STE100 (Simplified Technical English) where possible.

---

## 1. Result (short)

- **Design B works.** At 0.6 × UR3 scale (≈ 380 mm reach, 200 g payload) all joints have a margin of **2× or more**, with gravity **and** acceleration.
- At 0.7 × UR3 scale (≈ 440 mm reach) the J2 margin decreases to 1.8×. This is a possible "stretch" size.
- Each joint has a **3D-printed cycloidal reducer** (1:20 to 1:30), its own **MCU**, and connects to **one 4-wire CAN bus** (24 V, GND, CAN-H, CAN-L).
- The **2804 is a 12 V motor**. On the 24 V bus, the firmware **must** limit its phase voltage to 12 V and its current to 1 A (section 2.3).
- The motor encoders read the motor angle, not the joint angle. Each joint needs an **output index sensor** (v1) or an **output absolute sensor** (v2). Refer to section 7.

| Item | Value (0.6 scale) |
|---|---|
| Reach (J1 axis to flange) | ≈ 380 mm |
| Payload | 200 g |
| Arm mass (without base) | ≈ 1.2 kg |
| Large joint (J1–J3) | 4015, Ø56 × ≈ 75 mm |
| Small joint (J4–J6) | 2804, Ø44 × ≈ 56 mm |
| Max joint speed | ≈ 180°/s (J2) to ≈ 550°/s (J6) |
| Cost (estimate) | ≈ ¥1 150 – 1 250 |

---

## 2. Motor data and evaluation

### 2.1 Data (vendor tables)

| Item | 4015 (J1–J3) | 2804 (J4–J6) |
|---|---|---|
| Size | Ø45 × 25 mm (26.5 with magnet) | Ø34.5 × 15 mm (19.5 with magnet) |
| Mass | 145 g | 37 g |
| Slots / poles | 24N22P, 11 pole pairs | 12N14P, 7 pole pairs |
| Winding | Delta | Star (phase R = ½ line R) |
| Resistance | 5.4 Ω phase, 3.6 Ω line-to-line | 2.55 Ω phase, 5.1 Ω line-to-line |
| Inductance | 1.3 mH | 0.9 mH phase, 1.8 mH line |
| KV | 54 rpm/V | 220 rpm/V |
| Torque constant | 0.23 N·m/A (vendor) | 0.0434 N·m/A (Kt = Ke) |
| Voltage | 12–36 V, 24 V rated, 40 V max | 7.4–16 V, 12 V rated, 20 V short time |
| Rated / max current | 1.4 A / 4.9 A | 0.5 A (< 1 A is thermally OK) / 2 A |
| Rated / max torque | 0.32 / 0.68 N·m | 0.03 N·m (300 g·cm) / ≈ 0.087 N·m at 2 A |
| Hollow bore | 7.5 mm | 6.5 mm (magnet ring bore 5.5 mm) |
| Encoder magnet | diametric ring Ø10 × Ø5.5 × 2.5 mm | diametric ring Ø10 × Ø5.5 × 2.5 mm |
| Rotor holes | 4 × M2.5 on Ø15 and on Ø19, **3 mm deep max** | 4 × M2.5 on Ø16, **3 mm deep max**, 1 × Ø2 through |
| Stator holes | 4 × M2.5 on Ø26 and on Ø39, **3 mm deep max** | 4 × M2.5 on Ø19, **4 mm deep max**, 2 × Ø2 × 4 deep |
| Rotor inertia | not given | 3700 g·mm² |

Note: the 4015 vendor Kt (0.23) is 1.3× larger than 60/(2π·KV) = 0.177, and 0.68 N·m / 4.9 A = 0.14 N·m/A only (saturation near stall). **Measure the real torque per amp on the bench.**

### 2.2 Values for a closed, static joint

A robot joint holds a load and does not turn fast. Thus the rotor does not cool itself. The printed shell also keeps the heat in. Thus the continuous current must be less than the vendor rated current.

| Value | 4015 | 2804 |
|---|---|---|
| Continuous current (closed joint, hold) | ≈ 0.96 A (5 W copper loss) | ≈ 0.7 A (3.75 W copper loss) |
| Continuous torque | ≈ 0.22 N·m | ≈ 0.030 N·m |
| Peak torque (seconds) | ≈ 0.6–0.68 N·m | ≈ 0.087 N·m at 2 A |
| Firmware current limit | 3 A | 1 A (2 A short time only) |
| Firmware voltage limit | 24 V (bus) | **12 V** |

### 2.3 2804 on a 24 V bus — mandatory rules

The 2804 is rated for 12 V. At 24 V with the motor stopped, the current can become 24 V / 5.1 Ω ≈ 4.7 A. This is more than 2× the maximum current (2 A). The winding will burn.

Do these steps in the firmware of each 2804 joint:
1. Set `driver.voltage_power_supply = 24`.
2. Set `driver.voltage_limit = 12`. This limits the PWM duty cycle. Thus the motor never gets more than 12 V, also if the control loop has a fault.
3. Set `motor.voltage_limit` to approximately 3.5 V for the hold (3.5 V / 5.1 Ω ≈ 0.7 A). Increase it only for fast motion.
4. Set `motor.current_limit = 1.0` (estimated from voltage and phase resistance).
5. Put the limits in code that the CAN commands cannot change.

Alternative: put a small 24 V → 12 V buck converter (≈ ¥5, 2 A) in the J4 housing and supply J4–J6 from 12 V. This adds a hardware safety. But then the bus needs a fifth wire after J4. The firmware method is sufficient if you test it before you connect the motor.

### 2.4 Good points of the pair

1. **Same shop, same encoder magnet** (Ø10 × Ø5.5 × 2.5 mm), same driver, same firmware. Only the motor parameters change.
2. Both motors run with the same SimpleFOC mini V2 (8–35 V, 3 A). The motor currents are low (≤ 1 A continuous), thus the driver stays cold.
3. You do not need current sensing for v1. The resistance is high, thus current ≈ voltage / resistance at low speed. Voltage-mode FOC is sufficient.
4. The 2804 is light (37 g). Thus the J2 load decreases by ≈ 0.5 kg compared with six 4015 joints.

### 2.5 Problems and risks

1. **The hollow bore is not open.** The encoder chip is on the motor axis, below the shaft. Route the 4-wire bus outside the reducer, in a service loop. Limit each joint to approximately ±170°.
2. **Short screw threads.** Rotor holes: 3 mm max. 4015 stator holes: 3 mm max. 2804 stator holes: 4 mm max. A long screw can touch the winding or the magnets. Calculate each screw length: screw length = part thickness + thread depth − 0.5 mm.
3. **The driver has no MCU.** Add one MCU for each joint (section 6).
4. **Peak torque is higher than a printed reducer can hold.** The 4015 at 1:30 can make ≈ 15 N·m at the output. A printed Ø56 cycloidal reducer can fail at approximately 4–6 N·m. Use the firmware current limit to protect it.
5. **The 2804 driver board is larger than the motor.** The SimpleFOC mini V2 is 27 × 27 mm (38 mm diagonal). The 2804 is Ø34.5. Thus the small joint housing must be ≥ Ø44 mm, or the driver must go into the link tube.

### 2.6 Encoder board: use the round MT6701 board on all joints

| Board | Size | Chip | Interface | Fits in the 2804 outline (Ø34.5)? |
|---|---|---|---|---|
| Round MT6701 | Ø31 | 14-bit | SSI / ABZ / I2C | Yes |
| Square AS5600 | 33 × 33 (43 mm across corners) | 12-bit | I2C / analog | No, the corners extend |

Use the round **MT6701** board on all six joints. Then the firmware is the same in all joints. Supply it with 3.3 V. For SSI or ABZ, open the "IIC" solder bridge on the board.
The AS5600 is also acceptable for the wrist, because each joint has its own MCU (the fixed I2C address is not a problem). But it is 12-bit and its I2C read is slower.

---

## 3. Arm layout (UR3 kinematics, scaled)

| DH | UR3 (mm) | **0.6 scale (baseline)** | 0.7 scale (stretch) |
|---|---|---|---|
| d1 (base height) | 151.9 | 91 | 106 |
| a2 (upper arm) | 243.65 | 146 | 171 |
| a3 (forearm) | 213.25 | 128 | 149 |
| d4 (shoulder offset) | 112.35 | 67 | 79 |
| d5 (wrist 1 – wrist 2) | 85.35 | 51 | 60 |
| d6 (wrist 2 – flange) | 81.9 | 49 | 57 |
| Reach (approx.) | 500 | ≈ 380 | ≈ 440 |

Joint size ratio: UR3 wrist / base joint ≈ 0.7. Our ratio: Ø44 / Ø56 ≈ 0.79. Thus the arm has a correct UR look.
d4, d5 and d6 come from the joint lengths. Adjust them when the CAD is done.

---

## 4. Torque budget

Calculation: `calc/torque_budget.py`.
Load case: arm stretched out horizontally (worst gravity case) **plus** 5 rad/s² (≈ 290°/s²) joint acceleration. Reducer efficiency 0.75.
Margin = continuous joint torque / needed torque. The target is 1.5× or more. The extra margin is for friction, reducer losses and unknown masses.

### Design B — 0.6 scale, payload 200 g (baseline)

| Joint | Motor | Ratio | Module mass | Gravity | Needed | Continuous | Peak | Margin | Max speed |
|---|---|---|---|---|---|---|---|---|---|
| J1 base | 4015 | 1:20 | 275 g | – | 0.30 N·m | 3.3 N·m | 10 N·m | 11× | 270°/s |
| J2 shoulder | 4015 | 1:30 | 275 g | 2.05 N·m | 2.35 N·m | 5.0 N·m | 15 N·m | **2.1×** | 180°/s |
| J3 elbow | 4015 | 1:25 | 275 g | 0.88 N·m | 0.97 N·m | 4.2 N·m | 13 N·m | 4.3× | 220°/s |
| J4 wrist 1 | 2804 | 1:30 | 97 g | 0.25 N·m | 0.26 N·m | 0.68 N·m | 1.95 N·m | **2.7×** | 370°/s |
| J5 wrist 2 | 2804 | 1:25 | 97 g | 0.10 N·m | 0.10 N·m | 0.57 N·m | 1.6 N·m | 5.5× | 440°/s |
| J6 wrist 3 | 2804 | 1:20 | 97 g | 0.04 N·m | 0.04 N·m | 0.46 N·m | 1.3 N·m | 11× | 550°/s |

### Design B — 0.7 scale, payload 200 g (stretch)

| Joint | Needed | Continuous | Margin |
|---|---|---|---|
| J2 | 2.83 N·m | 5.0 N·m | 1.8× |
| J3 | 1.15 N·m | 4.2 N·m | 3.6× |
| J4 | 0.30 N·m | 0.68 N·m | 2.3× |

Notes:
- The 4015 rotor inertia is not given. An estimate (≈ 60 g at r ≈ 21 mm) gives ≈ 0.02 kg·m² at the J2 output through 1:30. At 5 rad/s² this adds ≈ 0.1 N·m. The margin is sufficient for this.
- The 2804 speeds are calculated with the 12 V limit.
- J1 has no gravity load, but it holds the full arm moment in its bearings. Use a larger bearing in the base (section 5.4).

### Comparison with Design A (six 4015 joints)

| | Design A (0.6 scale, 150 g) | Design B (0.6 scale, 200 g) |
|---|---|---|
| J2 margin | 1.3× (too low) | 2.1× |
| Arm mass | ≈ 1.7 kg | ≈ 1.2 kg |
| Wrist torque margin | 8× – 80× (wasted mass) | 2.7× – 11× |

---

## 5. Joint modules

### 5.1 Large joint (4015) — stack from output side to back

```
 output flange (bolts to next link)            ─┐
 2 × 61807 bearing (35×47×7), back to back       │ reducer ≈ 22 mm
 2 cycloid discs (180° out of phase)            │
 eccentric cam (bolts to rotor: 4×M2.5 on Ø19) ─┘
 4015 motor (rotor toward output)               ── 25 mm
 stator mount plate (4×M2.5 on Ø26)             ── 3 mm
 MT6701 board on standoffs, magnet gap ≈ 1 mm   ── 6 mm
 SimpleFOC mini V2 (27×27)                      ── 8 mm
 MCU + CAN transceiver                          ── 8 mm
 back cap with 2 bus connectors (in / out)      ── 3 mm
                                                 ≈ 75 mm long, Ø56 mm
```

### 5.2 Small joint (2804) — stack from output side to back

```
 output flange                                  ─┐
 2 × 61804 bearing (20×32×7), back to back       │ reducer ≈ 16 mm
 2 cycloid discs                                 │
 eccentric cam (bolts to rotor: 4×M2.5 on Ø16) ─┘
 2804 motor (rotor toward output)               ── 15 mm
 stator mount plate (4×M2.5 on Ø19, 2×Ø2 pins)  ── 3 mm
 MT6701 board (Ø31), magnet gap ≈ 1 mm          ── 5 mm
 SimpleFOC mini V2 (27×27, fits in Ø39 bore)    ── 8 mm
 MCU + CAN transceiver                          ── 8 mm
 back cap                                       ── 2 mm
                                                 ≈ 57 mm long, Ø44 mm
```

Note: in the 2804 drawing, the motor wires come out on the stator face, near the magnet. Make a slot in the stator mount plate for the wires.

### 5.3 Cycloidal reducer parameters

| Parameter | Large joint (4015) | Small joint (2804) |
|---|---|---|
| Ratio | J1 1:20, J2 1:30, J3 1:25 | J4 1:30, J5 1:25, J6 1:20 |
| Ring pins | ratio + 1 × Ø3 × 12 mm dowel pins | ratio + 1 × Ø2 × 8 mm dowel pins |
| Ring pin circle | Ø48 mm | Ø36 mm |
| Eccentricity | 0.8 – 1.0 mm (0.6 – 0.8 at 1:30) | 0.5 – 0.6 mm |
| Disc bearing | 6803 (17 × 26 × 5) | 6801 (12 × 21 × 5) |
| Output pins | 6 – 8 × Ø3 + Ø5 sleeves | 6 × Ø2 + Ø4 sleeves |
| Output bearing | 2 × 61807 (35 × 47 × 7) | 2 × 61804 (20 × 32 × 7) |
| Disc material | PA-CF or PETG | PA-CF or PETG |

The ratio is equal to the number of disc lobes. Use two discs 180° out of phase to cancel the vibration from the eccentric mass.
Check: with 31 pins (1:30) on Ø36, the pin pitch is 3.65 mm. This is sufficient for Ø2 pins. If the printed disc lobes are too small, use 1:25 at J4 (margin 2.2×).

### 5.4 Base

J1 holds the moment of the full arm (≈ 2.5 N·m at 0.6 scale). Put a large bearing in the base under the J1 output flange, for example a 6810 (50 × 65 × 7) or a 6812 (60 × 78 × 10). Make the base heavy, or bolt it to the table.

---

## 6. Electronics

### 6.1 Node in each joint

| Part | Example | Size | Note |
|---|---|---|---|
| MCU | ESP32-C3 SuperMini | 22.5 × 18 mm | Has CAN (TWAI). SimpleFOC uses LEDC PWM on the C3 |
| CAN transceiver | SN65HVD230 module | ≈ 20 × 15 mm | 3.3 V part |
| Driver | SimpleFOC mini V2 (DRV8316) | 27 × 27 mm | Supply the MCU from its 3.3 V buck output |
| Encoder | Round MT6701 board (SSI) | Ø31 | Same board on all joints |

The shop sells a test kit with an ESP32 board. Use it for the first bench test (section 9). It is too large for the joint.

Better MCU for v2: STM32G431 (FDCAN, 170 MHz, FPU) on one custom round PCB (Ø40 for the large joint, Ø36 for the small joint) with the driver, the CAN transceiver and the encoder chip. Then each joint becomes ≈ 15 mm shorter.

### 6.2 Bus and power

- Supply: 24 V, 5 A (or a 6S battery). Hold current: ≤ 1 A per 4015 joint, ≤ 0.7 A per 2804 joint.
- Bus: 4 wires through the arm: 24 V, GND, CAN-H, CAN-L. Use 24 AWG silicone wire for power and 26 AWG for CAN.
- Terminate the CAN bus with 120 Ω at the base and at J6.
- Host: a PC with a USB-CAN adapter, or one more ESP32 as the CAN master.
- Put a fuse and an emergency-stop switch on the 24 V line.

---

## 7. Joint absolute position

**v1 — index and homing (≈ ¥2 per joint)**
1. Put a small magnet in the rim of the output flange.
2. Put a digital Hall switch (for example DRV5032) in the housing, near the rim.
3. At power-on, turn each joint slowly until the Hall switch changes state. Then set the joint angle.
4. Keep the last angle in flash memory. Use it to select the shortest homing direction.
5. Home J2 and J3 first with low current. Then home the wrist joints.

**v2 — absolute angle at power-on (no homing motion)**
1. Cut gear teeth on the rim of the output flange (for example z = 91, module 0.5).
2. Put a pinion (z = 13) on a short shaft in the housing. The pinion turns 7 times for one output turn.
3. Put a small magnet on the pinion and a second MT6701 chip under it.
4. Use a reducer ratio that has no common factor with 7 (all ratios in section 5.3 are correct). Then the pair (motor angle, pinion angle) is different at each output position (vernier method).
5. The pinion sensor must be accurate to approximately ±6° of pinion angle.
6. The pinion needs a local housing diameter of ≈ Ø62 mm (large joint). For the small joint, use v1.

---

## 8. Bill of materials (estimate, Design B)

Prices are estimates in CNY. Check them before you buy.

| Part | Qty | Unit ¥ | Total ¥ |
|---|---|---|---|
| 4015 + MT6701 + SimpleFOC mini V2 kit | 3 | 128 | 384 |
| 2804 + MT6701 + SimpleFOC mini V2 kit (**ask the price**) | 3 | ≈ 90 | ≈ 270 |
| ESP32-C3 SuperMini | 6 | ≈ 12 | ≈ 72 |
| SN65HVD230 CAN module | 6 | ≈ 5 | ≈ 30 |
| 61807 bearing (large joints) | 6 | ≈ 6 | ≈ 36 |
| 61804 bearing (small joints) | 6 | ≈ 4 | ≈ 24 |
| 6803 / 6801 bearing (discs) | 6 + 6 | ≈ 3 | ≈ 36 |
| 6810 or 6812 bearing (base) | 1 | ≈ 15 | ≈ 15 |
| Dowel pins Ø3 and Ø2, assorted | 1 set | ≈ 30 | ≈ 30 |
| M2.5 / M3 screw set (many lengths) | 1 set | ≈ 30 | ≈ 30 |
| Hall switches + small magnets | 6 | ≈ 2 | ≈ 12 |
| Silicone wire + connectors | 1 set | ≈ 40 | ≈ 40 |
| 24 V 5 A power supply + fuse + E-stop | 1 | ≈ 70 | ≈ 70 |
| USB-CAN adapter | 1 | ≈ 50 | ≈ 50 |
| Filament (PETG + PA-CF) | ≈ 1 kg | ≈ 150 | ≈ 150 |
| **Total** | | | **≈ ¥1 250** |

---

## 9. Next steps

1. Ask the shop for the price of the 2804 kit with the **round MT6701** board. Ask for the 4015 rotor inertia.
2. Buy **one** 4015 kit and **one** 2804 kit. Use the shop ESP32 test kit for the first bench test.
3. Bench test of each motor, before you install a reducer:
   - Measure the torque per amp (Kt): a lever arm and a kitchen scale are sufficient.
   - Hold at the continuous current (0.96 A / 0.7 A) for 10 minutes. Keep the motor below 70 °C.
   - On the 2804: make sure that the 12 V voltage limit works before you connect the motor to 24 V.
4. Build **one J2 joint** (4015, 1:30) and **one J4 joint** (2804, 1:30). Measure:
   - Backlash at the output. The goal is less than 0.3°.
   - Torque before the reducer slips or breaks.
   - Efficiency: output torque / (motor torque × ratio).
5. Put the measured values in `calc/torque_budget.py`. Then freeze the scale (0.6 or 0.7).
6. Make the CAD for all joints, links and the base.

## 10. Sources

- 4015 and 2804 data: vendor (M创动工坊) Taobao listing tables, supplied by the user.
- DRV8316C (8 A peak, 95 mΩ): https://ti.com/product/DRV8316C
- SimpleFOC on ESP32-C3 (LEDC, MT6701): https://docs.espressif.com/projects/esp-iot-solution/en/latest/motor/foc/esp_simplefoc.html
- Printed cycloidal arm with SimpleFOC (SOMA): https://www.pcbway.com/project/sponsor/SOMA_a_desk_robot_arm_with_printed_cycloidal_joints_88f01946.html
- Printed cycloidal actuator with dual encoders: https://hackaday.io/project/157812-3d-printed-robot-actuator
