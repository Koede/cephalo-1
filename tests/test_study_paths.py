"""joint-study/sim scripts must resolve results/ and the arm CAD from their own location, not the cwd or /mnt."""
import os, re, subprocess, sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SIM = os.path.join(ROOT, "joint-study", "sim")


def _sources():
    for fn in sorted(os.listdir(SIM)):
        if fn.endswith(".py"):
            yield fn, open(os.path.join(SIM, fn), encoding="utf8").read()


def test_no_hard_coded_or_cwd_relative_paths():
    bad = []
    for fn, t in _sources():
        if "/mnt/" in t: bad.append(f"{fn}: /mnt path")
        if re.search(r'makedirs\(\s*"results"', t) or re.search(r'run\(\s*"results"\s*\)', t): bad.append(f"{fn}: cwd-relative results")
        if re.search(r'os\.path\.join\([^)]*"results"', t) and fn != "paths.py": bad.append(f"{fn}: builds its own results path")
        if re.search(r'"\.\.",\s*"arm"\)', t): bad.append(f"{fn}: stale ../arm dir")
    assert not bad, bad


def test_paths_module_points_at_committed_results(tmp_path):
    code = "import paths; print(paths.RESULTS); print(paths.ARM_PIN_HINGE)"
    env = {k: v for k, v in os.environ.items() if k != "JOINT_STUDY_RESULTS"}
    out = subprocess.run([sys.executable, "-c", f"import sys; sys.path.insert(0, {SIM!r}); {code}"],
                         cwd=tmp_path, env=env, capture_output=True, text=True, check=True).stdout.split()
    assert out[0] == os.path.join(ROOT, "joint-study", "results")
    assert os.path.isfile(os.path.join(out[1], "out_1m_13", "fit.json"))
