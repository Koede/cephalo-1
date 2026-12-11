"""Generate every artefact of the worked example (rotor drive board) from the single Python circuit description.

  python3 examples/run_example.py            (about 1 minute; needs kicad-cli, ngspice, pdftoppm, ImageMagick `convert`)

Writes into examples/out/:
  rotor_drive.kicad_sch (+ .kicad_pro, sym-lib-table, Cephalo0.kicad_sym)   KiCad 7 schematic
  rotor_drive.png                                                          rendered schematic
  rotor_drive_netlist.xml                                                  netlist exported by kicad-cli from the schematic file
  rotor_drive.cir                                                          SPICE netlist (board + testbench with pack, MCU timer, motor)
  rotor_drive_board_only.cir                                               SPICE netlist of the board alone
  bom.csv                                                                  bill of materials (generic parts, no MPN claimed)
  erc_report.txt                                                           electrical rules check (lib/erc.py, see README: kicad-cli 7 has no ERC)
  consistency_report.txt                                                   KiCad netlist versus SPICE netlist, per net and per pin
  spice_precharge.png                                                      pre-charge transient on the real board netlist (batch ngspice)
"""
import json, os, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, HERE)
import rotor_drive_circuit as rdc
from lib import kicad_gen as K, erc
from lib.simrun import run_tran

OUT = os.path.join(HERE, "out")


def main():
    os.makedirs(OUT, exist_ok=True)
    c = rdc.build()
    probs = c.check()
    print(f"{len(c.parts)} parts, circuit check problems: {len(probs)}")
    sch = os.path.join(OUT, "rotor_drive.kicad_sch")
    K.write_schematic(c, sch, paper="A2")
    xml = K.export_netlist_xml(sch, os.path.join(OUT, "rotor_drive_netlist.xml"))
    summ = erc.run_erc(sch, xml)
    erc.write_report(summ, os.path.join(OUT, "erc_report.txt"),
                     note="lib/erc.py: own implementation (kicad-cli 7.0.11 has no ERC). Pin-conflict matrix is from memory, see README.")
    print(f"ERC: {summ['errors']} errors, {summ['warnings']} warnings")
    K.export_png(sch, os.path.join(OUT, "rotor_drive.png"))
    board = c.spice_netlist()
    with open(os.path.join(OUT, "rotor_drive_board_only.cir"), "w") as f:
        f.write(board)
    full = c.spice_netlist(extra=rdc.testbench_lines(), extra_libs=rdc.TB_LIBS)
    with open(os.path.join(OUT, "rotor_drive.cir"), "w") as f:
        f.write(full)
    with open(os.path.join(OUT, "bom.csv"), "w") as f:
        f.write(c.bom_csv())
    with open(os.path.join(OUT, "rotor_drive_circuit.json"), "w") as f:
        f.write(c.to_json())
    cons = K.compare_connectivity(c, xml, board)
    with open(os.path.join(OUT, "consistency_report.txt"), "w") as f:
        f.write("KiCad netlist (kicad-cli, read from the .kicad_sch) versus SPICE netlist (parsed back from rotor_drive_board_only.cir)\n")
        f.write(f"overall: {'CONSISTENT' if cons['ok'] else 'MISMATCH'}\n")
        for k, v in cons.items():
            if k != "ok":
                f.write(f"{k}: {v if not isinstance(v, (list, dict)) or len(str(v)) < 4000 else str(v)[:4000]}\n")
        f.write(f"layout problems found by the generator (should be 0): {len(K.LAYOUT_PROBLEMS)}\n")
    print("consistency:", cons["ok"], "layout problems:", len(K.LAYOUT_PROBLEMS))
    precharge_plot(c)


def precharge_plot(c):
    """Pack connected, bus empty, switch off: bus charges through the 10 ohm resistor; at 15 ms the gate network turns Q1 on."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    tb = rdc.testbench_lines(include_motor=False)
    tb = [ln.replace("DC 0 external", "DC 0") for ln in tb]
    tb = [("Ven EN_PWR 0 PWL(0 0 15m 0 15.02m 3.3)" if ln.startswith("Ven ") else ln) for ln in tb]
    tb.append(".ic v(vbus)=0")
    deck = c.spice_netlist(extra=tb, extra_libs=rdc.TB_LIBS, title="precharge")
    t0 = time.time()
    r = run_tran(deck, 25e-3, 1e-6, ["v(vbus)", "v(vbat_in)", "v(vbat_f)", "v(q1g)"], tmax=20e-6, options=".options method=gear")
    print(f"precharge transient: {len(r['time'])} points, {time.time() - t0:.1f} s wall")
    t = r["time"] * 1e3
    i_r1 = (r["v(vbat_f)"] - r["v(vbus)"]) / 10.0          # R1 = 10 ohm (BOM), current through it; once Q1 is on this is the Q1 current drop / 10, not the switch current
    fig, ax = plt.subplots(3, 1, figsize=(7, 7), sharex=True)
    ax[0].plot(t, r["v(vbat_in)"], label="pack terminal"); ax[0].plot(t, r["v(vbus)"], label="bus")
    ax[0].set_ylabel("V"); ax[0].legend(); ax[0].grid(alpha=.3)
    ax[1].plot(t, i_r1); ax[1].set_ylabel("(Vbat_f - Vbus)/R1 (A)"); ax[1].grid(alpha=.3)
    ax[2].plot(t, r["v(q1g)"]); ax[2].set_ylabel("Q1 gate (V)"); ax[2].set_xlabel("ms"); ax[2].grid(alpha=.3)
    ax[0].set_title("Rotor drive board: precharge through R1, then Q1 on at 15 ms (batch ngspice, real netlist)")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "spice_precharge.png"), dpi=110)
    vb = r["v(vbus)"]
    print("bus before switch-on:", vb[(r["time"] > 14.5e-3) & (r["time"] < 15e-3)].mean(), "peak inrush through R1 (A):", i_r1.max())


if __name__ == "__main__":
    main()
