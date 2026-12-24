#!/bin/bash
# Runs every self-check of zing, ming and mingle, three at a time. Exit code 0: all passed.   ./check.sh [word]   only the checks with this word
# Needs ../zing/.venv (../zing/requirements.txt), ROS 2 Jazzy and node. Not in here: sim/rest.py (known to fail, zing/docs/plan.md), sim/check_load.py (long), rl/ (needs torch).
cd "$(dirname "$0")/.." || exit 1
source /opt/ros/jazzy/setup.bash
export MUJOCO_GL=egl OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=77
export logs; logs=$(mktemp -d)
one() {
  local log; log=$logs/$(tr -c 'a-zA-Z0-9\n' _ <<< "$1"); local t=$SECONDS
  if timeout 600 bash -c "$1" > "$log" 2>&1; then echo "ok    $1  ($((SECONDS - t)) s)"; else echo "FAIL  $1  ($log)"; tail -5 "$log"; exit 1; fi
}
export -f one
venv=zing/.venv/bin/python
grep -- "${1:-}" <<E2 | xargs -d '\n' -P 3 -I{} bash -c 'one "$1"' _ {}
$venv zing/sim/robot.py
$venv zing/sim/control.py
$venv zing/sim/feedback.py
$venv zing/sim/test_zing.py
$venv zing/sim/test_zing.py ming/sim/ming.xml
$venv zing/sim/pick.py 5
python3 zing/nav/ego.py check
python3 zing/nav/wake.py check
python3 zing/nav/steps.py check
python3 zing/nav/check_dock.py
python3 zing/nav/check_people.py
python3 mingle/lock/protocol.py
python3 mingle/lock/fuse.py
python3 mingle/lock/link.py
python3 mingle/sim/mingle.py
python3 mingle/sim/check_tag.py
python3 mingle/sim/dock.py 15
python3 mingle/demo/check_crew.py
python3 mingle/demo/brain.py zing check
cd mingle/web && npm test
E2
result=$?; [ $result = 0 ] && echo "all passed"; exit $((result != 0))
