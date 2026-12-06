# Body2 (version 2): what changed from body v1

Folder: `/home/user/cephalo-1/cephalo0/body2` (v1 is untouched in `../body`). `body_spec.json` is now `"version": 2`. Tags: [CAD] from the solids, [calc], [repo], [assumed], [sim] MuJoCo 4.1.0.

## Numbers, v1 to v2

| item | v1 | v2 | why |
|---|---|---|---|
| parts in the list | 106 (98 drawn, 8 lumped) | 248 (169 drawn, 79 lumps) | real rev 5 arm lumps (segments, servos, hardware per arm), lock housings, doublers, ESC plates, BMS |
| raw mass | 4.94 kg | 5.002 kg | real arm masses, housings, doublers, torque tube, ESC box 51.5 x 44 x 12, BMS |
| closed-loop mass (x1.05 + ballast) | 5.224 kg | 5.260 kg | same |
| hover rpm A / B | 1653 / 1894 | 1658 / 1900 | |
| torque per rotor | 2.76 N m | 2.78 N m | |
| electrical power | 1284 W | 1255 W | ESC loss model from the power study (8.2 W each at 2.76 N m), ring loss 2 mohm |
| hover time | 2.99 min | 3.06 min | 8S 2.7 Ah, 40 mohm [assumed], land by 27 V (same pack model as the power study 3.10 min) |
| spin inertia A / B about the mast | 0.0422 / 0.0368 kg m2 | 0.0278 / 0.0243 kg m2 | the real rev 5 arms carry less mass at the tip than the v1 placeholders |
| blade-tip ballast | 37.1 g on rotor B at r 0.32 m | 7.4 g on rotor A at r 0.32 m | the spin-inertia mismatch changed sign and size with the real arms |
| CG at stage zero | on the axis with 2 brass weights | x -0.51, y -0.21, z -30.6 mm (0.55 mm off axis) | brass weights removed (see below) |
| body checks | 53 PASS, 0 FAIL (+ 2 FAIL interface) | 60 PASS, 0 FAIL; ARMS-IF 8 PASS, 2 FAIL | the v1 interface FAILs (A servos in the B spokes, B Lk servo in the deck) are gone with rev 5; two new FAILs are real rev 5 findings (retracted bolt tails L2, L1 poke through the skin) |
| MuJoCo checks | smoke 16, physics 24 | smoke 16, physics 27 PASS 0 FAIL, robot smoke 27 PASS 0 FAIL | T4 added, robot added |
| bearing span | 7 mm | 13.2 mm (60 N wave washer preload) | gyro couple: static factor 2.1 to 3.8 at 2 rad/s |

## Design changes

1. **Rev 5 arms.** Pocket parts come from `rev5/stl/parts`, actuators from `rev5/arms_actuators.json`, joint data from `rev5/cephalo0_joints.json`. The shell cutters are the rev 5 body cutters and the proud B root hinge ears. The arms are now real lumps (every segment with its inertia tensor, three pocket servos, hardware) in `arm_masses.py`, not 20 g placeholders. The rev 5 hardware list carries a 3 g "lock cam and housing"; body2 draws and weighs those parts, so that 3 g is not counted again (12 g saved over four arms).
2. **Lock load path.** New `body_housings.py`: per bolt a bush (O8), housing (O12), cam sleeve (O16) and cam lever, one 2.3 mm Al doubler per slot side, the A drive (shaft extension, horn, link) and the B cross torque tube (O5, at x 118, z -18 in the arm frame; the v1 spot hit the swept crank and coupler by 5.3 mm; the new spot has a 1.6 mm silhouette gap). The doubler must be screwed and tied by a CFRP strap (not drawn, 10 g lumped).
3. **ESCs** moved from under the deck to the deck top (az 225 and 315, z 11 to 23, 2 mm Al plates): under the deck they hit the B-carried pocket sweep. **BMS** 62 x 30 x 8 added on the pack top. **Pack and BMS** offset on the tray (clamped to 1.5 mm) trims the CG.
4. **Rotor stack.** Bearing pair spaced 13.2 mm; wave washer and set-screw collar on the mast top; rotor board slot 6 mm (needs 5.6), board OD 71.2 mm with 4 M2.5 screws; B stator sleeve shortened 2 mm (clearance to the rotor A top collar 2.37 mm); sleeve notches rotated (A az 0, B az 180); 4 mast wall slots for the 10 AWG phase leads and the brush leads.
5. **Balance.** v1 brass slugs had 0.03 mm of CG authority and were removed. v2 uses the pack and BMS offset, two steel ballast cups on the stage outrigger ends (+-0.21 mm each) and the firmware stage neutral.
6. **Park.** v1 flat pin passes per rotor (0.52 / 0.34 deg) but the arm sees the difference of the two rotor errors: A-to-B worst case 0.86 deg against 0.573 deg. A tapered-nose pin gives 0.43 deg. The cone is not drawn.
7. **MuJoCo.** Arm lumps are child bodies of the rotors. T4 (motor-off coast catch) added. New `robot_mjcf.py`: the assembled robot, body plus the four rev 5 arm models with their real hinges, winches, bolts and servos, at rest in ball mode on a floor.

## Findings that were not in v1

- A-to-B relative park error (point 6).
- Rotor bearing static factor at a 2 rad/s vehicle rate was 2.1 with the 7 mm span (v1); 3.8 with 13.2 mm.
- Winding temperature with a two-node model: 107 C at the end of hover if the stator-to-mast thermal resistance is 0.25 K/W, 150 C at 2 K/W. A winding NTC and an abort at 130 C are required.
- Bolt bending at the B body-hinge lock: 937 MPa as drawn, 545 MPa with the lug bore starting at y 38.5, 279 MPa with an O5 bolt.
- The shell cannot be the load path of the B lock (50 N/mm point stiffness, 24 mm of deflection at 1369 N).
- Retracted bolt tails L2 (+0.76 mm) and L1 (+1.25 mm) poke through the inner skin.
- A rotor with the motor released is caught by the pin only below 4 rad/s (A) and 2 rad/s (B). Coast-down from hover takes 45 to 58 s to reach those speeds, so a park needs the ESC alive to brake (1.2 s at 50 A).

## Interface file changes (`body_spec.json`)

Version 2. Same top-level keys as v1 (`mass`, `rotors`, `motor`, `pack`, `steering`, `park`, `sweep_zones`, `slipring`, `electronics_volumes`, `bearings`, `mjcf`, `checks`) with new values, plus: `version`, `supersedes`, `mass.compare`, `mass.arm_masses_g`, `mass.ballast` (was `ballast_B_g`), `rev5_interface`, `power`, `locks`, `bearings_v2`, `thermal_v2`, `avionics`, `park_v2`, `mjcf_robot`. `mass.arm_placeholders` is now empty (the arm lumps are in `mass.parts` as `arm{k}_*`). `decisions_open` is empty; the open items are in `rev5_interface.findings_for_arm_engineer` and in `cephalo0-body2.md`.
