# Mini UR-style arm with 4015 BLDC joints — design study v0.1

Status: concept study v0.2 (vendor motor data added). No CAD yet. Reducer, mass and thermal numbers are estimates until you test a joint.
Writing style: ASD-STE100 (Simplified Technical English) where possible.

---

## 1. Result (short)

- The 4015 motor kit is **a good base for a UR-style mini arm**. It is not good as a direct-drive joint. Each joint needs a reducer of approximately 1:20 to 1:40.
- The motor is **heavy (145 g)**. Six 4015 joints make the arm heavy at the wrist. Then the shoulder (J2) has almost no torque margin.
- **Recommended layout (Design B):** use 4015 joints for J1, J2 and J3. Use a smaller motor (2804 class) for J4, J5 and J6. Real UR arms also use smaller wrist joints. This makes the "UR look" more correct, not less.
- **Alternative (Design A):** use 4015 for all six joints. With the vendor data, this is possible at approximately 350–380 mm reach with a 1:30 reducer at J2. The J2 margin is 1.5×.
- Use a **3D-printed cycloidal reducer** in each joint. Put **one small MCU in each joint** and connect all joints with **one 4-wire CAN bus** (24 V, GND, CAN-H, CAN-L).
- The motor encoder turns with the motor, not with the joint output. Thus the joint does not know its absolute angle at power-on. You must add an **output index sensor** (v1) or an **output absolute sensor** (v2). Refer to section 6.

---

## 2. Motor evaluation

### 2.1 Data

| Item | Value | Source |
|---|---|---|
| Size | Ø45 × 25 mm (26.5 mm with encoder magnet) | Vendor drawing |
| Stator | Ø40 × 15 mm, 24N22P, 11 pole pairs, delta | Vendor table |
| Mass | 145 g | Vendor table |
| Hollow shaft | Ø7.5 mm bore, shaft turns with the rotor | Vendor section B-B |
| Bearings | 2 × 6800ZZ (10 × 19 × 5) | Vendor drawing |
| Stator holes | 4 × M2.5 on Ø26, 4 × M2.5 on Ø39, **3 mm max depth** | Vendor drawing |
| Rotor holes | 4 × M2.5 on Ø15, 4 × M2.5 on Ø19, **3 mm max depth** | Vendor drawing |
| KV | 54 rpm/V | Vendor table |
| Back-EMF constant | 0.16 V/(rad/s), sine wave | Vendor table |
| Torque constant | 0.23 N·m/A | Vendor table |
| Resistance | 5.4 Ω phase (delta), 3.6 Ω line-to-line | Vendor table |
| Inductance | 1.3 mH | Vendor table |
| Voltage | 12–36 V recommended, 24 V rated, 40 V max | Vendor table |
| Rated point at 24 V | 0.32 N·m, 1.4 A, 1000 rpm, 33 W | Vendor table |
| Maximum torque | 0.68 N·m at 4.9 A (stall) | Vendor table |
| No-load current | 0.1 A at 24 V | Vendor table |
| Encoder magnet | diametric ring Ø10 × Ø5.5 × 2.5 mm, installed | Vendor table |

Note: Kt × 1.4 A = 0.32 N·m, thus the vendor rated point uses Kt = 0.23 N·m/A. But 0.68 N·m / 4.9 A = 0.14 N·m/A. Thus the torque is not linear near stall (magnetic saturation). Do not expect more than approximately 0.6 N·m.

The vendor Kt (0.23) is 1.3× larger than 60/(2π·KV) = 0.177. The vendor possibly uses a different current definition (RMS or amplitude). **Measure the real torque per amp on the bench** before you set the firmware current limits.

### 2.2 Calculated values for a closed joint

| Value | Result | Note |
|---|---|---|
| Copper loss at the vendor rated point | ≈ 10.6 W | 3 × 1.4² × (3.6 / 2). Free air, rotor turns and cools itself |
| Continuous torque, closed printed joint, static hold | ≈ 0.22 N·m at ≈ 0.96 A | Copper loss limit decreased to 5 W (no air flow, plastic shell) |
| Peak torque | ≈ 0.6–0.68 N·m | Seconds only. Needs 3–4.9 A |
| No-load speed at 24 V | ≈ 1300 rpm | 54 × 24 |

### 2.3 Good points

1. The current stays low: ≈ 1 A for a continuous hold, 1.4 A rated. The SimpleFOC mini V2 (DRV8316, 3 A continuous, 8 A peak) has sufficient capacity. The stall current (4.9 A) is above 3 A, thus set the firmware current limit to approximately 3 A. You do not need current sensing for v1. Voltage-mode FOC is sufficient, because current ≈ voltage / resistance at low speed.
2. The motor has precise dimensions and a clear mounting pattern. This makes the CAD easy.
3. The encoder board (Ø31) and the driver (27 × 27 mm) fit inside the Ø45 motor outline. Thus the joint stays a clean cylinder.
4. The price (≈ ¥128 for motor + encoder + driver) is low for a FOC joint.

### 2.4 Problems and risks

1. **Mass.** 145 g motor + ≈ 130 g for reducer, bearings, shell and electronics = ≈ 275 g per joint. Six joints = ≈ 1.7 kg. The wrist mass sets the J2 torque.
2. **The hollow bore is not open.** The encoder chip sits on the motor axis, below the shaft. Thus a cable cannot go straight through the joint. Route the 4-wire bus outside the reducer, in a service loop. Limit each joint to approximately ±170°.
3. **Short screw thread.** All M2.5 holes have a 3 mm maximum depth. A long screw can touch the winding or the magnet. Calculate each screw length carefully.
4. **The driver has no MCU.** You must add one MCU for each joint (section 5).
5. **The motor encoder is on the motor side.** With a 1:30 reducer, one motor turn is 12° of joint output. At power-on, the joint does not know which of the 30 motor turns it is on (section 6).
6. **Peak torque is much higher than the printed reducer can hold.** At 1:30 the motor can make ≈ 15 N·m peak at the output. A printed Ø55 cycloidal reducer can fail above approximately 4–6 N·m. Set a current limit in the firmware.

### 2.5 Encoder choice: MT6701, not AS5600

Use the **MT6701 board**. It has 14-bit resolution and an SSI interface. The AS5600 has 12-bit resolution and a slow I2C interface with a fixed address. The MT6701 board works at 3.3 V: connect its VDD to 3.3 V. In ABZ/SSI mode, open the I2C jumper on the board.

---

## 3. Arm layout (UR3 kinematics, scaled)

The UR3 has these DH lengths: d1 = 151.9, a2 = 243.65, a3 = 213.25, d4 = 112.35, d5 = 85.35, d6 = 81.9 mm, with joints of approximately Ø75–90 mm.
Our 4015 joint is approximately Ø56 mm. A **0.6 scale** UR3 has the same proportions.

| DH | UR3 (mm) | 0.6 scale (mm) | 0.55 scale (mm) |
|---|---|---|---|
| d1 (base height) | 151.9 | 91 | 84 |
| a2 (upper arm) | 243.65 | 146 | 134 |
| a3 (forearm) | 213.25 | 128 | 117 |
| d4 (shoulder offset) | 112.35 | 67 | 62 |
| d5 (wrist 1–2) | 85.35 | 51 | 47 |
| d6 (wrist 2–flange) | 81.9 | 49 | 45 |
| Reach (approx.) | 500 | ≈ 380 | ≈ 350 |

Note: d4 is the sum of the joint offsets. Adjust d4 to the real joint length when the CAD is done.

---

## 4. Torque budget

Calculation: `calc/torque_budget.py`. Worst case: arm stretched out horizontally, only gravity. Reducer efficiency 0.75.
"Margin" = continuous joint torque / needed torque. Use a margin of 1.5× or more, because acceleration adds torque.

### Design A — six 4015 joints, J2 1:30, J3 1:25, wrist 1:15

| Joint | Ratio | Module mass | Needed (0.6 scale, 150 g) | Needed (0.55 scale, 200 g) | Continuous | Margin | Max speed |
|---|---|---|---|---|---|---|---|
| J1 base | 1:20 | 275 g | – | – | 3.3 N·m | – | ≈ 270°/s |
| J2 shoulder | 1:30 | 275 g | 3.4 N·m | 3.3 N·m | 5.0 N·m | 1.5× | ≈ 180°/s |
| J3 elbow | 1:25 | 275 g | 1.5 N·m | 1.5 N·m | 4.2 N·m | 2.7× | ≈ 220°/s |
| J4–J6 wrist | 1:15 | 275 g each | ≤ 0.29 N·m | ≤ 0.31 N·m | 2.5 N·m | ≥ 8× | ≈ 360°/s |

Total arm mass ≈ 1.7 kg (without the base). J2 margin is 1.5×. This is the minimum acceptable value.
The wrist joints have **8×–80× too much torque**. This is mass that J2 must lift.

### Design B — 4015 for J1–J3, 2804 for J4–J6, payload 200 g (recommended)

| Joint | Motor | Ratio | Module mass | Needed (0.6 / 0.7 scale) | Continuous | Margin (0.6 / 0.7) |
|---|---|---|---|---|---|---|
| J1 base | 4015 | 1:20 | 275 g | – | 3.3 N·m | – |
| J2 shoulder | 4015 | 1:30 | 275 g | 2.1 / 2.5 N·m | 5.0 N·m | 2.4× / 2.0× |
| J3 elbow | 4015 | 1:25 | 275 g | 0.9 / 1.1 N·m | 4.2 N·m | 4.6× / 3.9× |
| J4 wrist 1 | 2804 | 1:25 | ≈ 100 g | 0.25 / 0.29 N·m | 0.65 N·m | 2.6× / 2.3× |
| J5 wrist 2 | 2804 | 1:25 | ≈ 100 g | 0.10 / 0.12 N·m | 0.65 N·m | ≥ 5× |
| J6 wrist 3 | 2804 | 1:15 | ≈ 100 g | 0.04 N·m | 0.39 N·m | 10× |

Design B gives a **larger arm (0.6–0.7 scale, 380–440 mm reach)** and a **larger payload (200 g)**, with **less mass (≈ 1.2 kg)**.
2804 data used (not vendor data yet): ≈ 42 g, KV ≈ 150, ≈ 5.6 Ω, Kt ≈ 0.064 N·m/A (iPower GM2804 class). The vendor says its encoder board fits all its motors. **Ask the vendor if it sells a 2804 (or 3505) kit.**

### Gravity compensation (optional)

A spring in the J2 joint can hold part of the arm weight. This can add approximately 30–50 % torque margin at J2. Add it only if the tests show that J2 is too hot.

---

## 5. Joint module

### 5.1 Stack (4015 joint, from output side to back)

```
 output flange (bolts to next link)            ─┐
 2 × 61807 bearing (35×47×7), back to back       │ reducer section ≈ 22 mm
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

### 5.2 Cycloidal reducer (printed)

| Parameter | J1 / J3 / A-wrist | J2 |
|---|---|---|
| Ratio | 1:20 – 1:30 | 1:30 – 1:40 |
| Ring pins | ratio + 1 steel dowel pins, Ø3 × 12 mm | Ø3 × 12 mm |
| Ring pin circle | Ø48 mm | Ø48 mm |
| Eccentricity | 0.8 – 1.0 mm | 0.6 – 0.8 mm |
| Disc bearing | 6803 (17 × 26 × 5) on the cam | same |
| Output pins | 6 – 8 × Ø3 dowel pins + Ø5 sleeves | same |
| Output bearing | 2 × 61807 (35 × 47 × 7) | same |
| Material | PETG or PA-CF discs, PLA+ shell is OK | PA-CF discs |

Use two discs 180° out of phase. This removes the vibration from the eccentric mass. The ratio is equal to the number of disc lobes, and is an integer.

For the 2804 wrist joint, scale the same design: Ø36 pin circle, 6804 or 61804 output bearings, Ø2 pins.

### 5.3 Electronics in each joint (node)

| Part | Example | Size | Note |
|---|---|---|---|
| MCU | ESP32-C3 SuperMini | 22.5 × 18 mm | Has CAN (TWAI). SimpleFOC uses LEDC PWM on the C3 |
| CAN transceiver | SN65HVD230 module | ≈ 20 × 15 mm | 3.3 V part |
| Driver | SimpleFOC mini V2 (DRV8316) | 27 × 27 mm | Use its buck output (3.3 V) for the MCU |
| Encoder | MT6701 board (SSI) | Ø31 | |

Better MCU for v2: STM32G431 (FDCAN, 170 MHz, FPU). Use it on a custom Ø44 round PCB that has MCU + driver + CAN + encoder chip on one board. Then the joint becomes approximately 15 mm shorter.

### 5.4 Bus and power

- Supply: 24 V (6S battery or 24 V 5 A power supply). One joint uses ≤ 1 A at hold.
- Bus: 4 wires through the arm: 24 V, GND, CAN-H, CAN-L. Use 26 AWG silicone wire, or 24 AWG for the power wires.
- Terminate the CAN bus with 120 Ω at the base and at J6.
- Host: a PC with a USB-CAN adapter, or one more ESP32 as a CAN master.
- Add a fuse and an emergency-stop switch on the 24 V line.

---

## 6. Joint absolute position

The MT6701 reads the motor angle. It does not read the joint output angle directly.

**v1 — index and homing (simple, ≈ ¥2 per joint)**
1. Put a small magnet in the rim of the output flange.
2. Put a digital Hall switch (for example DRV5032) in the housing, near the rim.
3. At power-on, turn each joint slowly until the Hall switch changes state. Then set the joint angle.
4. Keep the last angle in flash memory. Use it to select the shortest homing direction.
5. Home J2 and J3 first with low current. Do the wrist joints next.

**v2 — absolute angle at power-on (no homing motion)**
1. Cut gear teeth on the rim of the output flange (for example z = 91, module 0.5).
2. Put a pinion (z = 13) on a short shaft in the housing. The pinion turns 7 times for one output turn.
3. Put a small magnet on the pinion and a second MT6701 chip under it.
4. Use a reducer ratio that has no common factor with 7 (for example 1:30). Then the pair (motor angle, pinion angle) is different at each output position. This is a vernier method.
5. The pinion sensor must be accurate to approximately ±6° pinion angle. This is possible, but the gear backlash must be small.
6. Note: the pinion needs a local housing diameter of approximately Ø62 mm.

A potentiometer is also possible: use a 10-turn potentiometer on a 1:6 pinion. It is cheaper, but it is larger (Ø22 body) and it wears. The magnetic method is better.

---

## 7. Bill of materials (estimate, Design B, 6 joints)

Prices are estimates in CNY. Check the prices before you buy.

| Part | Qty | Unit ¥ | Total ¥ |
|---|---|---|---|
| 4015 + MT6701 + SimpleFOC mini V2 kit | 3 | 128 | 384 |
| 2804 + encoder + driver kit (ask vendor) | 3 | ≈ 90 | ≈ 270 |
| ESP32-C3 SuperMini | 6 | ≈ 12 | ≈ 72 |
| SN65HVD230 CAN module | 6 | ≈ 5 | ≈ 30 |
| 61807 bearing (4015 joints) | 6 | ≈ 6 | ≈ 36 |
| 61804 / 6704 bearing (wrist joints) | 6 | ≈ 4 | ≈ 24 |
| 6803 / 6801 bearing (disc) | 12 | ≈ 3 | ≈ 36 |
| Dowel pins Ø3 / Ø2, assorted | 1 set | ≈ 30 | ≈ 30 |
| M2.5 / M3 screw set (several lengths) | 1 set | ≈ 30 | ≈ 30 |
| Hall switches + small magnets | 6 | ≈ 2 | ≈ 12 |
| Silicone wire + connectors (GH1.25 / XT30) | 1 set | ≈ 40 | ≈ 40 |
| 24 V 5 A power supply + fuse + E-stop | 1 | ≈ 70 | ≈ 70 |
| USB-CAN adapter | 1 | ≈ 50 | ≈ 50 |
| Filament (PETG + PA-CF for discs) | ≈ 1 kg | ≈ 150 | ≈ 150 |
| **Total** | | | **≈ ¥1 230** |

Design A (six 4015 kits) costs approximately the same: 6 × ¥128 = ¥768 for the motor kits.

---

## 8. Next steps

1. Done: vendor KV and resistance are in the calculator. Get the same data for the 2804 (or 3505) kit.
2. Ask the vendor about a 2804 or 3505 kit with the same encoder board.
3. Buy **one** 4015 kit first. Build **one** J2 joint with a 1:30 cycloidal reducer.
4. Test the J2 joint on a bench lever arm:
   - Measure the motor torque per amp (Kt) directly, before the reducer is installed.
   - Hold torque at 1 A for 10 minutes. Measure the motor temperature. Keep it below 70 °C.
   - Measure the backlash at the output. The goal is less than 0.3°.
   - Measure the peak torque until the reducer slips or breaks.
5. Update the torque budget with the test results. Then select Design A or Design B.
6. Make the CAD for all joints and links.

## 9. Sources

- 4015 data: vendor (M创动工坊) Taobao listing tables, supplied by the user.
- 2804 reference data: https://shop.iflight.com/ipower-gm2804-gimbal-motor-pro1153 , https://wiki.dfrobot.com/fit1034/
- DRV8316C (8 A peak, 95 mΩ): https://ti.com/product/DRV8316C
- SimpleFOC on ESP32-C3 (LEDC, MT6701): https://docs.espressif.com/projects/esp-iot-solution/en/latest/motor/foc/esp_simplefoc.html
- Printed cycloidal arm with SimpleFOC (SOMA): https://www.pcbway.com/project/sponsor/SOMA_a_desk_robot_arm_with_printed_cycloidal_joints_88f01946.html
- Printed cycloidal actuator with dual encoders: https://hackaday.io/project/157812-3d-printed-robot-actuator
