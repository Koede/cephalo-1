"""Slip ring model generator.  N channels; each channel: brush contact resistance RC/NB with white noise on the resistance
(ngspice TRNOISE), ring-to-ring capacitance CX between neighbours, ring-to-ground CG.
Ports: in1..inN (stator/brush side), out1..outN (rotor/ring side), gnd.
Closed forms (tests): DC drop = I*RC/NB; crosstalk step on a neighbour into a high-impedance victim:
dV = dVin * CX/(CX+CG+Cload); noise rms on the drop = I*SIGR/NB at the sample instants (k*DTN).
ngspice TRNOISE interpolates linearly between the Gaussian samples (measured in the tests), so between samples the rms is lower
(SIGR/sqrt(2) at the midpoint) and the spectrum is sinc^2 shaped, not flat.  Choose DTN much shorter than the time scale you care about."""
import os

MODEL_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "models")


def slipring_subckt(n: int) -> str:
    ins = " ".join(f"in{i}" for i in range(1, n + 1))
    outs = " ".join(f"out{i}" for i in range(1, n + 1))
    L = [f"* SLIPRING{n}: {n} circuits.  PARAMS RC contact resistance per brush (ohm), NB brushes per ring in parallel,",
         "*   SIGR rms contact-resistance noise per brush (ohm), DTN noise sample time (s), CX ring-ring and CG ring-ground capacitance (F).",
         "*   Contact noise is white resistance noise: v = i * (RC + n(t)) / NB.  No wear, no temperature, no bounce.",
         f".subckt SLIPRING{n} {ins} {outs} gnd PARAMS: RC=0.03 NB=2 SIGR=0.01 DTN=2u CX=20p CG=30p"]
    for i in range(1, n + 1):
        L += [f"Vs{i} in{i} m{i} 0",
              f"Vn{i} nr{i} 0 DC 0 TRNOISE({{SIGR}} {{DTN}} 0 0 0 0 0)",
              f"Bc{i} m{i} out{i} V = I(Vs{i})*((({{RC}})+V(nr{i}))/({{NB}}))",
              f"Cg{i} out{i} gnd {{CG}}"]
        if i < n:
            L.append(f"Cx{i} out{i} out{i + 1} {{CX}}")
    L.append(f".ends SLIPRING{n}")
    return "\n".join(L) + "\n"


def write_models():
    for n in (4, 8, 12):
        with open(os.path.join(MODEL_DIR, f"slipring{n}.lib"), "w") as f:
            f.write(slipring_subckt(n))


if __name__ == "__main__":
    write_models()
