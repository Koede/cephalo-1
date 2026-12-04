#!/bin/sh
# Rebuild the old /home/claude/octodrone module layout (the chassis / receiver / Cephalo-2 code hard-codes those paths)
# as symlinks into this repo, plus the sk3d stand-in.  Safe to re-run.
set -e
REPO=$(cd "$(dirname "$0")/../../.." && pwd)
CODE=$REPO/project-docs/claude/code
OD=${OCTODRONE:-/home/claude/octodrone}
mkdir -p $OD/centaur/legs_v2 $OD/centaur/arms_scale $OD/ceph2 $OD/hippos/tailarm
for f in sk3d centaur_study; do ln -sf $REPO/cephalo2/centauri_leap/clearance/$f.py $OD/$f.py; done
for f in $CODE/centaur_*.py; do n=$(basename $f | sed 's/^centaur_//'); ln -sf $f $OD/centaur/$n; ln -sf $f $OD/$n; done
ln -sf $CODE/centaur_legs_v2_study.py $OD/centaur/legs_v2/legs_v2_study.py
ln -sf $CODE/centaur_arm_scale_study.py $OD/centaur/arms_scale/arm_scale_study.py
for f in $REPO/cephalo2/*.py $REPO/cephalo2/hand3e/*.py; do ln -sf $f $OD/ceph2/$(basename $f); done
ln -sf $CODE/hand3_mesh.py $OD/ceph2/hand3_mesh.py
ln -sf $CODE/hippos/sff_core.py $OD/ceph2/handmount.py
for f in $CODE/hippos/*.py; do ln -sf $f $OD/hippos/$(basename $f); done
for f in $CODE/hippos/tailarm/*.py; do ln -sf $f $OD/hippos/tailarm/$(basename $f); done

# ceph2 workspace (hippos1.md): cephalo4 = tailarm/cephalo4_arm.py (adds the pod argument), viz4_arm from tailarm/
ln -sf $CODE/hippos/tailarm/cephalo4_arm.py $OD/ceph2/cephalo4.py
ln -sf $CODE/hippos/tailarm/viz4_arm.py $OD/ceph2/viz4_arm.py
ln -sf $CODE/hippos/sff_core.py $OD/ceph2/sff_core.py
echo "workspace at $OD"
