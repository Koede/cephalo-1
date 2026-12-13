"""C++ kernels: host tests (23 controller vectors, FOC, filters), cross-compile for the Cortex-M4F, QEMU instruction counts."""
import json
import os
import subprocess

import pytest

AV = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BENCH = os.path.join(AV, "bench")


def test_host_tests_pass_all_23_vectors():
    subprocess.check_call(["python3", "make_vectors_txt.py"], cwd=BENCH, stdout=subprocess.DEVNULL)
    subprocess.check_call(["g++", "-O2", "-std=c++17", "-Isrc", "src/controller.cpp", "src/foc.cpp", "src/imu_filter.cpp", "src/host_test.cpp", "-o", "out/host_test"], cwd=BENCH)
    r = subprocess.run(["./out/host_test", "out/vectors.txt"], cwd=BENCH, capture_output=True, text=True)
    lines = r.stdout.splitlines()
    assert r.returncode == 0, "\n".join(l for l in lines if l.startswith("FAIL"))
    assert sum(1 for l in lines if l.startswith("PASS vector_") and "vector_count" not in l) == 23
    assert any(l.startswith("PASS foc_current_step") for l in lines)
    assert any(l.startswith("PASS gyro_chain_notch") for l in lines)


def test_cross_compile_and_sizes():
    subprocess.check_call(["./build_fw.sh"], cwd=BENCH, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    assert os.path.exists(os.path.join(BENCH, "out", "bench.elf"))
    txt = open(os.path.join(BENCH, "out", "sizes.txt")).read()
    assert "controller.o" in txt and "foc.o" in txt and "imu_filter.o" in txt


def test_qemu_instruction_counter_is_calibrated_and_numbers_are_sane():
    subprocess.check_call(["python3", "cycle_estimate.py"], cwd=BENCH, stdout=subprocess.DEVNULL)
    r = json.load(open(os.path.join(BENCH, "out", "bench_report.json")))
    assert r["calibration_insn_per_iteration_expected_2"] == pytest.approx(2.0, abs=0.01)
    k = r["kernels"]
    assert 100 < k["controller_fly"]["instructions_per_call"] < 3000
    assert k["foc_step"]["cycles_high"] < 17000 * 0.5          # one FOC step must fit in half of a 10 kHz period at 170 MHz
    assert r["flight_mcu_load_percent_at_170MHz"]["cycles_high"]["total_percent"] < 20
    assert r["esc_mcu_load_percent_at_170MHz"]["cycles_high"]["foc_20kHz_percent"] < 40
