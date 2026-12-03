"""Shared paths for the joint-study scripts, resolved from this file so they work from any cwd.

RESULTS defaults to joint-study/results; set JOINT_STUDY_RESULTS to write somewhere else.
"""
import os

SIM = os.path.dirname(os.path.abspath(__file__))
STUDY = os.path.dirname(SIM)
REPO = os.path.dirname(STUDY)
RESULTS = os.path.abspath(os.environ.get("JOINT_STUDY_RESULTS", os.path.join(STUDY, "results")))
ARM_PIN_HINGE = os.path.join(REPO, "arm-pin-hinge")


def res(*parts):
    """Path under RESULTS."""
    return os.path.join(RESULTS, *parts)
