# Rev 5 arm mass table (per arm; arms 0 and 2 are group A, arms 1 and 3 group B)

Provenance: segment masses [CAD] solid volume x PETG 1.27 g/cm3 x 40 % fill [assumed], plus steel pins and brass bushes [CAD volumes, density assumed]; servos [repo] servo table; all other rows [assumed] as tagged in parts_list.csv.

## Segment masses (g), root to tip

| group | rev4 | rev5 |
|---|---|---|
| A | 26.3, 28.8, 27.5, 25.4, 26.0, 24.7, 23.3, 21.9, 20.6, 15.5 | 26.3, 26.5, 30.7, 27.2, 25.9, 24.6, 23.0, 21.7, 20.3, 15.5 |
| B | 31.0, 28.8, 27.2, 25.3, 23.4, 21.5, 15.8 | 30.9, 28.6, 27.2, 25.3, 23.1, 21.2, 15.8 |

## Totals per arm (g)

| item | A rev4 | A rev5 | B rev4 | B rev5 |
|---|---|---|---|---|
| segments (moving ones, with pins and bushes) | 184.9 | 189.0 | 173.1 | 172.1 |
| servos (winch, crank, lock selector) | 143.5 | 143.5 | 143.5 | 143.5 |
| all parts of the arm drive and segments | 352.6 | 357.7 | 343.4 | 345.7 |

Blade mass (segments beyond the exit hinge, from loads.json): A 185 g rev4, 189 g rev5; B 142 g rev4, 141 g rev5 [CAD, assumed fill].

Servos in the pocket (rotor-carried): A group 74.5 + 55 + 14 = 143.5 g per arm; B group the same [repo servo table]. They sit in the pockets, not on the blade.

## All rows (arm 0 = group A, arm 1 = group B)

| arm | part | qty | material | each (g) | total (g) | mounted on | source |
|---|---|---|---|---|---|---|---|
| 0 | segment 2 | 1 | PETG shell 40 % fill (PA-CF at stop pads) + steel pin + brass bushes | 30.69 | 30.69 | moves | [CAD] solid x density x fill [assumed] |
| 0 | segment 3 | 1 | PETG shell 40 % fill (PA-CF at stop pads) + steel pin + brass bushes | 27.25 | 27.25 | moves | [CAD] solid x density x fill [assumed] |
| 0 | segment 4 | 1 | PETG shell 40 % fill (PA-CF at stop pads) + steel pin + brass bushes | 25.93 | 25.93 | moves | [CAD] solid x density x fill [assumed] |
| 0 | segment 5 | 1 | PETG shell 40 % fill (PA-CF at stop pads) + steel pin + brass bushes | 24.59 | 24.59 | moves | [CAD] solid x density x fill [assumed] |
| 0 | segment 6 | 1 | PETG shell 40 % fill (PA-CF at stop pads) + steel pin + brass bushes | 23.03 | 23.03 | moves | [CAD] solid x density x fill [assumed] |
| 0 | segment 7 | 1 | PETG shell 40 % fill (PA-CF at stop pads) + steel pin + brass bushes | 21.66 | 21.66 | moves | [CAD] solid x density x fill [assumed] |
| 0 | segment 8 | 1 | PETG shell 40 % fill (PA-CF at stop pads) + steel pin + brass bushes | 20.29 | 20.29 | moves | [CAD] solid x density x fill [assumed] |
| 0 | segment 9 | 1 | PETG shell 40 % fill (PA-CF at stop pads) + steel pin + brass bushes | 15.54 | 15.54 | moves | [CAD] solid x density x fill [assumed] |
| 0 | servo STS3215 (arm0_W) | 1 | servo | 55.0 | 55.0 | cap shell wall (pocket, polar angle 25 to 63.8 deg from the bottom pole, all parts below z = -32.8) | [repo] octopus-drone/cephalo1-design-state.md, joint-study/s |
| 0 | servo STS3250 (arm0_SL) | 1 | servo | 74.5 | 74.5 | cap shell wall (pocket, polar angle 25 to 63.8 deg from the bottom pole, all parts below z = -32.8) | [repo] same: 4.9 N m stall, 74.5 g (rated stall/3 assumed in |
| 0 | servo SCS0009 (arm0_LK) | 1 | servo | 14.0 | 14.0 | cap shell wall (pocket, polar angle 25 to 63.8 deg from the bottom pole, all parts below z = -32.8) | [repo] joint-study/sim/servos.py: 14 g, 23.2 x 12.1 x 25.3 m |
| 0 | winch spool Ø20 with cord anchor | 1 | 6061 alu | 6.0 | 6.0 | on the winch servo horn | [assumed] |
| 0 | cord Ø1.0 braid (UHMWPE class), about 0.4 m | 1 | UHMWPE braid | 0.4 | 0.4 | winch to last cord joint | [assumed] spec, not a part number |
| 0 | crank arm + coupler (2 links) incl. crank pin Ø3 | 1 | steel/alu | 9.0 | 9.0 | crank on S_L horn; coupler to the lever pin on the exit-hinge segment | [assumed] |
| 0 | lock bolt Ø4 steel dowel with spring | 1 | hardened steel dowel | 3.0 | 3.0 | cap/band shell wall (pocket, bolt housing) | [assumed] |
| 0 | lock cam + housing | 1 | PA-CF | 3.0 | 3.0 | cap/band shell wall (pocket) | [assumed] |
| 0 | hard up-stop pad (steel insert Ø6 in the exit hinge lug, propeller bore) | 1 | hardened steel | 0.5 | 0.5 | swinging segment 2 (lug band) | [assumed] sized for 1.77 N m and 2.1 kN, see note |
| 0 | lever pin Ø3 (coupler to the swinging segment) | 1 | hardened steel | 0.5 | 0.5 | swinging segment (exit hinge lug) | [assumed] |
| 0 | tail knuckle torsion springs (A: joints 7-9) | 3 | spring steel | 0.4 | 1.2 | tail joints (seat cut in the centre barrel) | [assumed] 0.5 N m/rad |
| 0 | hinge pin retention (E-clip in the ring groove, Ø4 / Ø3 pins, 2 per joint) | 16 | spring steel | 0.1 | 1.6 | pin ends | [assumed] |
| 1 | segment 0 | 1 | PETG shell 40 % fill (PA-CF at stop pads) + steel pin + brass bushes | 30.91 | 30.91 | moves | [CAD] solid x density x fill [assumed] |
| 1 | segment 1 | 1 | PETG shell 40 % fill (PA-CF at stop pads) + steel pin + brass bushes | 28.6 | 28.6 | moves | [CAD] solid x density x fill [assumed] |
| 1 | segment 2 | 1 | PETG shell 40 % fill (PA-CF at stop pads) + steel pin + brass bushes | 27.16 | 27.16 | moves | [CAD] solid x density x fill [assumed] |
| 1 | segment 3 | 1 | PETG shell 40 % fill (PA-CF at stop pads) + steel pin + brass bushes | 25.26 | 25.26 | moves | [CAD] solid x density x fill [assumed] |
| 1 | segment 4 | 1 | PETG shell 40 % fill (PA-CF at stop pads) + steel pin + brass bushes | 23.12 | 23.12 | moves | [CAD] solid x density x fill [assumed] |
| 1 | segment 5 | 1 | PETG shell 40 % fill (PA-CF at stop pads) + steel pin + brass bushes | 21.17 | 21.17 | moves | [CAD] solid x density x fill [assumed] |
| 1 | segment 6 | 1 | PETG shell 40 % fill (PA-CF at stop pads) + steel pin + brass bushes | 15.84 | 15.84 | moves | [CAD] solid x density x fill [assumed] |
| 1 | servo STS3215 (arm1_W) | 1 | servo | 55.0 | 55.0 | band shell wall (pocket, polar angle 63.8 to 86.6 deg from the bottom pole, all parts below z = +6.0) | [repo] octopus-drone/cephalo1-design-state.md, joint-study/s |
| 1 | servo STS3250 (arm1_SL) | 1 | servo | 74.5 | 74.5 | band shell wall (pocket, polar angle 63.8 to 86.6 deg from the bottom pole, all parts below z = +6.0) | [repo] same: 4.9 N m stall, 74.5 g (rated stall/3 assumed in |
| 1 | servo SCS0009 (arm1_LK) | 1 | servo | 14.0 | 14.0 | band shell wall (pocket, polar angle 63.8 to 86.6 deg from the bottom pole, all parts below z = +6.0) | [repo] joint-study/sim/servos.py: 14 g, 23.2 x 12.1 x 25.3 m |
| 1 | winch spool Ø20 with cord anchor | 1 | 6061 alu | 6.0 | 6.0 | on the winch servo horn | [assumed] |
| 1 | cord Ø1.0 braid (UHMWPE class), about 0.4 m | 1 | UHMWPE braid | 0.4 | 0.4 | winch to last cord joint | [assumed] spec, not a part number |
| 1 | crank arm + coupler (2 links) incl. crank pin Ø3 | 1 | steel/alu | 9.0 | 9.0 | crank on S_L horn; coupler to the lever pin on the exit-hinge segment | [assumed] |
| 1 | lock bolt Ø4 steel dowel with spring | 3 | hardened steel dowel | 3.0 | 9.0 | cap/band shell wall (pocket, bolt housing) | [assumed] |
| 1 | lock cam + housing | 1 | PA-CF | 3.0 | 3.0 | cap/band shell wall (pocket) | [assumed] |
| 1 | lever pin Ø3 (coupler to the swinging segment) | 1 | hardened steel | 0.5 | 0.5 | swinging segment (exit hinge lug) | [assumed] |
| 1 | tail knuckle torsion springs (B: joints 5-6) | 2 | spring steel | 0.4 | 0.8 | tail joints (seat cut in the centre barrel) | [assumed] 0.5 N m/rad |
| 1 | hinge pin retention (E-clip in the ring groove, Ø4 / Ø3 pins, 2 per joint) | 14 | spring steel | 0.1 | 1.4 | pin ends | [assumed] |
