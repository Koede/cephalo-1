"""Stage 6 campaign configuration.  Every scenario script that builds a plant or a controller goes through this module, so that one environment variable switches a whole study:

  CX_CFG     JSON dict, any of:
    aero:   {"a_scale": 1.0, "cd0_scale": 1.0, "clmax_scale": 1.0, "kappa": 0.7, "enable_ground": true, "inc_offset_deg": 0.0, "inflow": "dynamic"|"static"|"none", "incidence_deg": -1}
    sensor: {"gyro_noise": 1.0, "accel_noise": 1.0, "flow_delay_n": 2, "flow_noise": 1.0, "flow_scale": 1.03, "range_drop": 0.0, "range_burst": null}
    ctrl:   controller module constants / GAINS overrides, e.g. {"GAINS": {"kith": 0.5, "kiv": 0.2, "int_th_max": 0.23}, "OM_A0": 182.6, "TRIM_RATE": 0.0}
    esc_limit: torque limit (N m) that the autopilot commands to both ESCs, default 3.6 (the ESC model peak is 3.9)
  CX_OUTDIR  sub-folder of out/ and traces/ for the results of the study (default: none = out/ and traces/)
  CX_TAG     string added to every output name before the extension
Nothing here changes the plant physics except through the documented options.  Defaults reproduce the stage 6 nominal plant."""
import os, sys, json
PHYS = os.path.dirname(os.path.abspath(__file__))
CFG = json.loads(os.environ.get("CX_CFG", "{}") or "{}")
OUTDIR = os.environ.get("CX_OUTDIR", "")
TAG = os.environ.get("CX_TAG", "")


def aero_kwargs():
    """(polar, aero_opts, incidence_deg) for RobotPlant from the config"""
    a = dict(CFG.get("aero", {}))
    polar = None
    if any(k in a for k in ("a_scale", "cd0_scale", "clmax_scale", "k_scale")):
        sys.path.insert(0, PHYS)
        import aero_mj
        polar = dict(aero_mj.plan_polar())
        polar["a"] = polar["a"] * a.pop("a_scale", 1.0); polar["cd0"] = polar["cd0"] * a.pop("cd0_scale", 1.0)
        polar["clmax"] = polar["clmax"] * a.pop("clmax_scale", 1.0); polar["k"] = polar["k"] * a.pop("k_scale", 1.0)
    inc = a.pop("incidence_deg", -1.0)
    return polar, a, inc


def sensor_kwargs():
    return dict(CFG.get("sensor", {}))


def plant(PL, **kw):
    """RobotPlant with the study's aero and sensor options (kw: xml, mu, extra_mass_kg, aero ...)"""
    polar, aopts, inc = aero_kwargs()
    kw.setdefault("aero", True); kw.setdefault("extra_mass_kg", 0.25)
    if kw.get("aero"):
        kw.setdefault("incidence_deg", inc); kw.setdefault("polar", polar); kw.setdefault("aero_opts", aopts)
    kw.setdefault("sensor_opts", sensor_kwargs())
    return PL.RobotPlant(**kw)


def apply_ctrl(C):
    """override constants of flight2/controller.py in this process: {"GAINS": {...}, "OM_A0": ..} (names as in the module)"""
    for k, v in CFG.get("ctrl", {}).items():
        if k == "GAINS": C.GAINS.update(v)
        else: setattr(C, k, v)
    return C
