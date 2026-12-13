#!/usr/bin/env bash
# Tools for the Cephalo-0 electronics, physics and firmware work (Ubuntu 24.04, run as root).
# ngspice 42 + shared lib (circuit simulation), KiCad 7 (kicad-cli: ERC, DRC, netlists, plots),
# gcc-arm-none-eabi + QEMU (cross-compile and run firmware), Python packages.  MuJoCo and manifold3d come from cephalo2/setup_env.sh.
set -e
apt-get update -qq
apt-get install -y --no-install-recommends ngspice libngspice0 libngspice0-dev kicad kicad-symbols kicad-footprints \
    gcc-arm-none-eabi libnewlib-arm-none-eabi qemu-system-arm cmake g++
pip install --quiet matplotlib schemdraw networkx sympy PySpice spicelib kiutils skidl coacd
