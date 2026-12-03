# Cephalo-2 single arm on the desk stand: full sim (2026-11-19)

Follows `claude/arm-desk-test.md` (model, base, standing modes). This run adds what that one left out.
Code: `claude/code/arm_full.py` (imports `arm_desk.py`; `python3 arm_full.py`, ~3 min). Viewer: artifact "Cephalo-2 arm desk test" (66 s replay + results table). Simulation only; nothing measured.

## Added to the model
- **Detent clutches** on j0 and j2-j7, in series between each servo and its link (j1 rigid). Slip torque = clutch fraction x stall x line tension / 60 N; travel +-25 deg (j0), +-40 deg. Law: stiff to the slip torque, then constant torque, springs back (est.). Shell stops act on the link, so a stop impact passes through the clutch.
- **Winch line modes:** soft 25 N, firm 60 N, tight 150 N.
- **Servo heating index:** first-order, time constant 60 s (est.), 1.0 = steady state at rated torque.
- **Rotor thrust** along the hand axis up to 21.5 N (hand3 low estimate) with 0.63 N m reaction torque.
- **Shove** on the hand (horizontal force at the rotor centre).
- **Fist envelope** (fingers folded, r 45 x 45 mm beyond the blade plane, est., not from the hand CAD).
- **Hold-up fold:** on power loss the arm drives itself to Z-park from stored energy.

## Results
**Clutches while holding:** no slip in any mode on tight or firm. Firm margin is thinnest in the flat reach, 1.10 x. On soft the level and reach modes (cobra, side lean, reach, look down) slip. Use tight on the desk.

**Power cut with clutches (3 friction cases, tight; mid friction, firm):**
- Z-park and exactly-vertical stand: no movement.
- Every other mode still falls and the hand still hits the desk (0.5-3.3 m/s).
- Gear load in the falls: worst 0.80 x the assumed strip limit (was 2.0-3.7 x with rigid joints). Largest clutch slip 2.2 deg tight, 4.2 deg firm; no clutch reached its travel stop.

**Hold-up fold to Z-park, from every mode:** 68-201 J, 3.0-5.5 s, peak 9.2 A, no contact on the way (straight joint-space path). Worst case: reach + yaw, 201 J. About 6.4 F at 12 V covers it with a 1.5 x margin (discharge to 7 V). Part not selected.

**Rotor thrust (ramp to 21.5 N, tight):**
| Mode | OK up to | First thing to give |
|---|---|---|
| Stand tall | 21.5 N | nothing (thrust lifts the arm; stand 37.8 N stays down) |
| Lean 20 | 21.3 N | base slides |
| Question mark | 18.9 N | a servo at stall |
| Reach flat out | 10.6 N | base tips (9.6 deg by full thrust) |
| Cobra, hand level | 7.0 N | a servo at stall, then the arm is pushed back |
On firm: cobra 6.0 N and question mark 16.8 N (clutch slip). Spin the rotor only standing tall unless the base is clamped.

**Shove on the hand, standing tall:** soft 2.8 N (clutch slips), firm 6.4 N (clutch slips), tight 6.8 N (servo at stall). Base starts to tip at 9.0 N and goes over beyond that.

**Heating:** hold times before index 1.0 from cold: reach flat out 11 s, reach + yaw 13 s, side lean 18 s, cobra 20 s, look down 52 s; the other modes have no limit. The 66 s demo run ends at 1.45 (over): too much reach time back to back.

**Powered run (66 s):** no unplanned contact; peak 0.97 x stall; arm bus peak 9.1 A, mean 4.5 A; clutch slip <= 1.0 deg; base tilt <= 1.3 deg (during the fast fold).

**Collisions, random joint sets (20,000):** fingers out 21.3 % collide (desk 15.6, base 10.6, self 5.7); fist 14.5 % (desk 11.3, base 7.3, self 2.8).

## Not covered
Fingers as moving bodies and the spinning rotor's gyroscopic load; cable drag; real clutch hysteresis; a measured thermal model; measured back-drive friction and gear strip limit; base CAD.
