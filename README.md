# N20_arm

Mini desktop robot arm project.

Current direction: UR-style 6-DOF arm: 4015 BLDC joints for J1–J3, 2808 for the wrist, ~500 mm reach (FOC, cycloidal reducers, CAN bus).

- Design study: [docs/4015_arm_design.md](docs/4015_arm_design.md)
- Torque budget calculator: `python3 calc/torque_budget.py`
