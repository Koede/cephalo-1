# Body shell v4.1: no front hip pod

**What changed.** The v4 shell bulges out and down over the old (legs_v2) front hip actuator at (219, 368) mm. The rev C and rev D front
legs have no actuator there: their pivot is at (236, 468) mm. The bulge only got in the way, and the front middle links ran into it
even when standing. v4.1 leaves that bulge out. The spine profile, neck collar, rear pods, seams and 2.5 mm wall are the same as v4.

| Exact mesh distance (mm, minus = overlap) | v4 | v4.1 |
|---|---|---|
| Front leg to shell, standing (30 / 85 deg) | -5.5 | clear |
| Front leg to shell, worst of 0 to 60 deg pivot, 45 to 135 deg flex, 10 deg sideways, 8 deg twist | -30.3 | 3.3 |
| Hind leg to shell, same kind of sweep | -6.3 | -6.3 |
| Hind leg to shell, over the whole ravine walk | 6.3 | 6.3 |
| Shell wall to the girdle frame and packs inside | 10.8 | 4.0 |
| Shell wall mass (PA-CF at 1.18 g/cm3) | 1.73 kg | 1.60 kg |
| Largest print panel (bed 256 mm) | fits | 239 |

**Cost.** Less room inside the front of the shell: 4 mm to the frame instead of 11 mm. Nothing else is housed there today.

**Still open.** The hind lower link touches the shell only when folded all the way back (pivot -10 deg, flex 130 deg, twisted 8 deg),
which no walk uses. The front leg's body-side hardware still overlaps the neck receiver and the roots of arms 1 and 6
(see `../clearance/README.md`). The shell is a surface model; bosses, lips and fasteners are not drawn, and it has not been stress checked.

**Going back.** `body_export.py` in `../ravine` uses v4.1 when `shell_v41.npz` is here and the v4 shell when it is not.

`python3 shell_v41.py` redraws the shell and reruns every number above (`checks.json`).
