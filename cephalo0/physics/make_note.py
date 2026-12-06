"""Builds cephalo0-physics.md: the stage 6 section (text below, tables from report_tables.py) on top, the stage 5 note (archive_stage5/cephalo0-physics_stage5.md) unchanged below it, labelled.
python3 make_note.py     (the numbers in the text were typed from the result files named next to them; the tables are generated)"""
import os, re
import report_tables as RT
PHYS = os.path.dirname(os.path.abspath(__file__))
TXT = open(os.path.join(PHYS, "note_stage6.in")).read() if os.path.exists(os.path.join(PHYS, "note_stage6.in")) else ""
ST5 = open(os.path.join(PHYS, "archive_stage5", "cephalo0-physics_stage5.md")).read()
tables = dict(T_AERO=RT.t_aero(), T_THRUST=RT.t_thrust(), T_HEADROOM=RT.t_headroom(), T_SEEDS=RT.t_seeds(), T_F34=RT.t_f34(), T_POLICIES=RT.t_policies(), T_SWEEPS=RT.t_sweeps(), T_GAINS_CMD=RT.t_gains_cmd(), T_HOVER_START=RT.t_hover_start())
for k, v in tables.items(): TXT = TXT.replace("{{" + k + "}}", v)
banner = "\n\n---\n\n# STAGE 5 (kept as it was written: rev 5 arms, 18 deg fixed-pitch blade model, controller v2)\n\nEverything below this line is the stage 5 note. Its numbers belong to the rev 5 model and are NOT the rev 6 results. Where the two differ, the stage 6 section above is current.\n\n"
open(os.path.join(PHYS, "cephalo0-physics.md"), "w").write(TXT + banner + ST5)
print("wrote cephalo0-physics.md", len(TXT) + len(ST5), "characters;", "unfilled placeholders:", re.findall(r"@@[A-Z_0-9]+@@|\{\{T_[A-Z0-9_]+\}\}", TXT))
