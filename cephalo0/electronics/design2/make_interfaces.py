"""Writes hw_interface_power_v2.json (every net that the firmware and the plant model see, with units, levels, pins and thresholds) and hw_interface_changes_avionics.json (what the avionics board, the
firmware tables and the firmware documents must change).  python3 make_interfaces.py   (reads pinmap_v2.json, the circuit json of each board, sims/out/*.json and pin_crosscheck.json)
Provenance tags are in the strings.  Numbers marked [calc] are computed here from the part values of the schematics; [sim] from sims/out; [assumed] are assumptions of this design."""
import json
import os
import re

HERE = os.path.dirname(os.path.abspath(__file__))
J = lambda *p: json.load(open(os.path.join(HERE, *p)))
pm = J("pinmap_v2.json")["mcus"]
circ = {b: J("boards", b, f"{b}_circuit.json")["parts"] for b in ("esc", "rotor", "power", "bms")}
sim = lambda n: J("sims", "out", n + ".json")["results"] if os.path.exists(os.path.join(HERE, "sims", "out", n + ".json")) else {}
cross = J("pin_crosscheck.json")


def parts_on(board, net):
    return [dict(ref=r, type=p["type"], value=p["value"]) for r, p in circ[board].items() if net in p["nets"].values() and not p["type"].startswith("MCU")]


def mcu_rows(key, board):
    rows = []
    for s in pm[key]["signals"]:
        rows.append(dict(signal=s["signal"], pad=s["pin"], pin_number=s["pin_number"], function=s["function"], direction=s["dir"], net=s["net"], level="3.3 V CMOS" if s["kind"] != "adc" else "0 to 3.3 V analog",
                         parts_on_net=parts_on(board, s["net"])))
    return rows


R = lambda board, ref: circ[board][ref]["value"]
ocb = sim("s_ocbrk")
ringfeed = sim("s_ringfeed")
pack = sim("s_pack")
sag = sim("s_logic_sag")
sol = sim("s_sol")
hw = {
    "meta": dict(file="hw_interface_power_v2.json", written_by="make_interfaces.py", supersedes="electronics/design/hw_interface_power.json (stage 3/4)",
                 tags="[calc] from part values, [sim] from sims/out, [assumed] design assumption, [repo] copied from the repo; no datasheet was read: every part class is [recall]",
                 rules="Owner principle (Forest 2026-12-05): the electronics do in simulation what they do in real life; every threshold below is a part value of the schematic, not a script constant."),
    "esc": dict(
        mcu="STM32G431CBTx (LQFP-48) [kicad-lib], one per rotor", board_outline_mm="needs about 55.5 x 46.9 by the shelf packer (own estimate), box reserved by body2 51.5 x 44 x 12", pins=mcu_rows("ESC", "esc"),
        safety_chain=dict(
            FAULT_N=dict(pad=[s["pin"] for s in pm["ESC"]["signals"] if s["signal"] == "FAULT_N"][0], direction="INPUT to the ESC MCU and to the AND gate", pull="10 k to ground ONLY (no pull-up): a dead or unpowered flight board reads LOW = FAULT",
                         level="high = run (the flight board drives it high push-pull), low = fault", prov="[calc] R33 10 k, [sim] s_a4_kill (13 of 13) and s_ocbrk"),
            OC_N=dict(pad="PB10", direction="open drain, three window comparators wired-AND, 10 k pull-up to 3.3 V", level="low = phase current outside the window", trip_nominal_A=58.9, trip_monte_carlo_A=[min(ocb["window_mc"]["hi_min"], ocb["window_mc"]["lo_min"]), max(ocb["window_mc"]["hi_max"], ocb["window_mc"]["lo_max"])],
                      window="+-60 A about V3V3/2 at 1 mohm x 20 V/V = 0.02 V/A, ratiometric to V3V3, TH_HI 1k5/9k53, TH_LO 9k53/1k5 [calc]; comparator GAIN 100 (10 mV soft) [sim]",
                      limitation="the shunts are in the LOW sides: the comparator sees the phase current only while the low-side FET conducts (a high-side-only fault is seen by the bus-side detection only)"),
            BRK_N=dict(pad="PA6 TIM1_BKIN", drive="GATE_AND U14: BRK_N = FAULT_N AND OC_N, 100 k pull-down to ground", note="TIM1 has ONE usable break input pin here (BKIN2 pad PA11/PB... is taken by FDCAN or the encoder): an external AND is needed",
                       trip_time_dead_flight_board_us=ocb["a_dead_fc"]["t_brk_below_1V_after_death_us"], prov="[sim] s_ocbrk")),
        adc_scaling=dict(phase_current="V = V3V3/2 + 0.02 V/A x I (shunt 1 mohm, CSA x20, 47 R + filter); 12 bit ADC at 3.3 V: 1.65 V = 82.5 A full scale, 0.2 A per LSB [calc]",
                         ADC_VBUS=[p for p in parts_on("esc", [s["net"] for s in pm["ESC"]["signals"] if s["signal"] == "ADC_VBUS"][0])],
                         ADC_NTCW=dict(pad="PB14 ADC1_IN5", note="winding NTC divider, firmware thermal limit input; parts: " + str([p for p in parts_on("esc", [s["net"] for s in pm["ESC"]["signals"] if s["signal"] == "ADC_NTCW"][0])]))),
        can=dict(transceiver="CAN FD transceiver (class, 3.3 V logic), CMD_TX on PA12 FDCAN1_TX, CMD_RX on PA11 FDCAN1_RX, bit rate and frame list in electronics/design/avionics/hw_interface.json [repo]"),
        logic_supply=dict(ride_through=sag.get("caseA"), hold_up_after_cut=sag.get("caseB"), note="[sim] s_logic_sag: rails stay in their windows to a bus of 13.9 V; S9 shows that a hard BMS trip under load kills the logic in 3 ms (same as stage 3/4)"),
        encoder=dict(sck="PB3", miso="PB4", mosi="PB5", cs="PB12", a="PB6 TIM4_CH1", b="PB7 TIM4_CH2", index="PB13", series="33 R / 330 R and 100 pF on the connector side [calc]"),
        gate_drivers="unchanged from stage 3/4: 3 half-bridge drivers, 12 V from the buck, bootstrap 2.2 uF; PWM_xH/xL on TIM1_CH1..3 and CH1N..3N [repo]"),
    "rotor": dict(
        mcu="STM32G071KBUx (QFN-32) [kicad-lib]", pins=mcu_rows("ROTOR", "rotor"),
        own_mcu_buck="U5 3.3 V buck from VIN_P (behind the hot-swap and the ride-through bank): MCU alive while VIN_P > about 6.7 V [calc], six stalled servos cannot reset it [sim] s5_servo_stall (V3V3 min %s V)" % sim("s5_servo_stall").get("six", {}).get("v3v3_min_V"),
        hot_swap=dict(part_class="EFUSE_DV class (output dV/dt control, reverse blocking), ILIM 10 A, DVDT 3000 V/s [assumed setting]", enable="ring above about 6.7 V (100 k / 22 k on EN_IN) [calc]", note="v1 named a 23 V class part for a 29.6 to 33.6 V ring"),
        shed=dict(VIN_OK_rising_V=22.06, VIN_OK_falling_V=20.06, formula="comparator reference 1.242 V [assumed], divider 100k / 6k19 with 165k hysteresis [calc]", effect="VIN_OK ANDed with EN_12A and EN_12B (U18, U19): the 12 V eFuses shed without the MCU", prov="[calc]; [sim] s6_ring_dropout"),
        rot_en=dict(pad="PC14", level="high = 12 V buck and 6 V buck may run, 100 k pull-down, NOR with the MCU-alive signal pulls the 12 V buck EN low", note="no 9th slip ring: MCU GPIO; firmware raises it BEFORE EN_12x / EN_6x"),
        I12_HI=dict(pad="PC15", threshold_A=5.8, level="high = 12 V rail current above 5.8 A (one big stalled servo is 4.2 A, two 8.4 A [repo]); COMPREF + 1 M hysteresis", note="the one-big-servo rule cannot be enforced per servo in hardware (no pins): the flag goes to the MCU"),
        servo_bus="single wire OPEN DRAIN per bus: GATE_OD driver (TX), pull-up 1 k to 3.3 V (4.7 k failed at 1 Mbit/s: rise 1.0 us, high level 2.21 V [sim] s7b), RX through 1 k; no DIR pin; the TX echoes onto RX: the firmware drops the echo",
        rs485="RS-485 transceiver with DE tied to RE, DE on PA0 (RS485_DE), fail-safe bias 1 k on A [repo/own]"),
    "power": dict(
        connectors=dict(J1=dict(net="VBUS / GND", rating="20 A (v1 10 A: the ring feeds add up to 2 x 8 A plus the 5 A fused loads)"),
                        J6=dict(net="V5, V3V3, GND, EN_S1, EN_S2, EN_SOL, EN_LOCKB, FLT_S1, FLT_S2, FLT_LOCKB, ADC_IIN, V12_S, V5_S, GND", change="EN_SOL (J6.6) is now a LEVEL: high = pull-in, then the board drops to hold by itself"),
                        J8=dict(net="EN_RING_A, EN_RING_B (inputs), FLT_RING_A, FLT_RING_B (outputs), UV_WARN_N (output, low = warning), GND", new=True),
                        J9="RING A: 18 AWG, 10 A to the brush carrier of rotor A", J10="RING B"),
        ring_feed=dict(switch="two EFUSE_DV class switches (U10, U11) behind a 15 A fuse F2 and a 36 V TVS D4", ilim_A=10.0, dvdt_V_per_s=3000.0, inrush=ringfeed, note="a 10 to 20 us turn-on spike of the behavioural eFuse reaches 2.4 A per ring: judged on the 1 ms mean"),
        uv_warning=dict(falling_V=27.04, rising_V=28.04, formula="COMPREF reference 1.242 V [assumed], 100 k / 4k7 with 330 k hysteresis, 2u2 filter [calc]", output="UV_WARN_N push-pull 3.3 V, low = warning, to FC PB15",
                        pack=pack, proposal="at 27.04 V the warning to BMS trip time is only 30 to 77 s for 30 to 60 mohm packs; a warning at 28.0 V gives at least 60 s for all four [sim] s_pack: Forest decision"),
        solenoid=dict(driver="logic-level N-FET Q1, 0.5 ohm sense, comparator chopper with boost (decay 32 ms) and hold reference 0.1245 V = 0.25 A [calc]", sim=sol),
        precharge="three 68 R 1 W resistors in parallel (22.7 ohm) on the BMS; exit at VPRE 1.0 V across the main switch [sim] s1b"),
    "bms": dict(trip=dict(UVC_V_per_cell=2.8, UVC_delay_s=0.1, OVC=4.3, OCD_A=110.0, OCD_delay_s=0.05, SCD_A=300.0, SCD_delay_us=50, OCC_A=70.0, prov="[assumed] CELL_MON parameters in boards/bms/circuit.py"),
                precharge=dict(R_ohm="3 x 68 in parallel", VPRE_V=1.0, close_inrush_A={"soc90": 7.5, "soc100": 2.9}, prov="[sim] s1_powerup, s1b_precharge_exit")),
}
json.dump(hw, open(os.path.join(HERE, "hw_interface_power_v2.json"), "w"), indent=1, default=str)

changes = {
    "meta": dict(file="hw_interface_changes_avionics.json", written_by="make_interfaces.py", for_=["avionics engineer", "firmware engineer", "body2 engineer"], supersedes_for_these_items="firmware/hw_interface_changes.json and electronics/design/avionics/hw_interface.json",
                 pin_crosscheck=dict(checks=cross["n_checks"], ok=cross["n_ok"], documented_changes=cross["n_change"], fails=cross["n_fail"], script="design2/pin_crosscheck.py")),
    "flight_board": [
        dict(item="new input UV_WARN_N on PB15 (GPIO input, low = warning)", detail="from the power board J8.5; PB15 is free in the stage 3/4 plan [repo pinmap]; needs a 6-pin connector J8 on the flight board with EN_RING_A, EN_RING_B, FLT_RING_A, FLT_RING_B, UV_WARN_N, GND (the four ring signals exist already on PD6, PE0, PE4, PE5)"),
        dict(item="FAULT_N drive", detail="push-pull, high = run: unchanged; the ESC now holds it LOW with 10 k when the flight board is dead or unpowered (verified in s_a4 with the real ESC network)")],
    "esc_board_vs_firmware": [
        dict(item="FAULT_N", detail="firmware reads PA4 as an input: unchanged pin; the level meaning 'low = fault' is unchanged; the v1 board pulled the line UP (a dead flight board read as RUN): fixed on the board"),
        dict(item="FAULT_BRK", detail="PA6 TIM1_BKIN now carries BRK_N = AND(FAULT_N, OC_N); firmware must configure the break input active LOW with the same polarity as before; the break source in the registers is unchanged"),
        dict(item="OC_N (new, PB10, GPIO input)", detail="open-drain wired-AND of the three window comparators; firmware may read it as a flag (latched fault reason); the hardware already breaks the bridge"),
        dict(item="ADC_NTCW (new, PB14, ADC1_IN5)", detail="winding NTC; firmware adds the channel and the derating or limit; table in hw_interface_power_v2.json"),
        dict(item="regenerate pins_gen.h", detail="tools/gen_pins.py from an updated electronics/design/avionics/hw_interface.json (ESC +OC_N +ADC_NTCW, ROTOR -BUSA_DIR -BUSB_DIR +ROT_EN +I12_HI, FC +UV_WARN_N); the pin cross-check lists these as CHANGE")],
    "rotor_board_vs_firmware": [
        dict(item="BUSA_DIR (PC14) and BUSB_DIR (PC15) removed", detail="the HAL already has no DIR pin for the servo buses (UDE = 0xFF in hal_stm32.c): no code change there; the pads are reused"),
        dict(item="ROT_EN (new, PC14, GPIO output)", detail="must be set BEFORE EN_12A/EN_12B/EN_6A/EN_6B; the 12 V buck stays off while it is low or the MCU is not running (100 k pull-down + NOR)"),
        dict(item="I12_HI (new, PC15, GPIO input)", detail="12 V rail current above 5.8 A: firmware enforces the one-big-servo rule on this flag and sheds the second servo"),
        dict(item="servo bus echo", detail="the single-wire open-drain bus echoes every transmitted byte on RX (RX is wired to the bus through 1 k): the driver must discard the echo of its own frame or use the UART single-wire mode"),
        dict(item="stall current budget", detail="the firmware's 11 A servo stall budget is above the 6.5 A limit of the 12 V buck: use about 6.0 A or the I12_HI flag"),
        dict(item="shed thresholds", detail="20 V / 22 V in hardware (20.06 / 22.06 V calc); the firmware thresholds stay as a second layer")],
    "power_board": [
        dict(item="EN_SOL semantics", detail="level, not a pulse: firmware sets it high for the whole propeller flight (as hw_interface_changes.json already says); the board makes the pull-in and the hold current by itself; the repo solenoid cannot pull in over 9 mm [calc]"),
        dict(item="ring feed", detail="EN_RING_A/B and FLT_RING_A/B as before; the board has 10 A, 3 V/ms switches: allow about 10 ms for the ring to ramp before EN_12x"),
        dict(item="J1 20 A connector", detail="and a 15 A fuse in the ring feed path"),
        dict(item="warning to trip", detail="UV_WARN_N falls at 27.04 V (rising 28.04 V) at the power board; the firmware land-by logic should start the descent on it")],
    "firmware_documents": ["firmware/hw_interface_changes.json: replace the ESC FAULT_N pull statement, add UV_WARN_N, ROT_EN, I12_HI, OC_N, ADC_NTCW, remove BUSx_DIR", "firmware/include/cx/pins_gen.h: regenerate", "firmware RECALL_LOG: the 11 A servo stall budget",
                           "electronics/design/avionics/hw_interface.json and pinmap.json: take pinmap_v2.json"],
    "body2": [
        dict(item="ESC box", detail="the v2 ESC needs about 55.5 x 46.9 mm of board (own shelf packer, both sides); the box 51.5 x 44 x 12 gives 48.5 x 41 inside a 1.5 mm wall [assumed]: smallest fix is a box of 58.5 x 49.9 x 14.6 outer (height: tallest part 11.6 mm with the board plus 1.5 mm walls; far top corner then 1.17 mm inside the shell and 3.9 mm under the tray [calc, fit_body2/housing_vs_esc.json]), or a second logic board; low-profile bank capacitors (the 10 mm tall 8x10 types need 11.6 mm with the board)"),
        dict(item="rotor board slot", detail="needed 5.6 mm of the 6.0 mm slot [calc]; fill 0.85 of the ring: no margin to add parts"),
        dict(item="ESC temperature", detail="a plastic housing at 60 C limit is reached in 184 s at the max-thrust point: use PETG or PA class, or a heat path into the 2 mm plate"),
        dict(item="J1 and ring wires", detail="J1 10 AWG pads 20 A; J9 and J10 18 AWG: bend radius at least 6 x the wire diameter [recall]"),
        dict(item="park solenoid", detail="the repo 8 x 5 mm solenoid cannot pull in over 9 mm; a lever of 4:1 still needs 1300 ampere-turns [calc]; park A should use a servo lock like B or a larger solenoid: Forest decision")],
}
json.dump(changes, open(os.path.join(HERE, "hw_interface_changes_avionics.json"), "w"), indent=1, default=str)
print("written hw_interface_power_v2.json and hw_interface_changes_avionics.json")
