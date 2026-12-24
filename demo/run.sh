#!/bin/bash
# One recorded run of the browser demo: the hall, both robots' own SLAM and navigation, and what each of them said.
#   demo/run.sh shift          the whole shift          ROUNDS="1A,7S2;8S6,2D;M" demo/run.sh trial          only these rounds
#   AFTER=shift_1 demo/run.sh shift          goes on after the last finished round of the recording shift_1; export.py joins the two
# Needs the map: demo/data/map/demo.db (zing/nav/check.sh map with WORLD=warehouse HALL=demo). Result: demo/data/<name>/
cd "$(dirname "$0")/.." || exit 1
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST MUJOCO_GL=egl OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
name=${1:?name of the run}; out=$PWD/demo/data/$name; nav=$PWD/../zing/nav
[ -e "$out/world.pkl" ] && { echo "$out already holds a recording: delete it first or use another name"; exit 1; }
mkdir -p "$out"; rm -f "${out:?}"/*
[ "$(pgrep -fc '^python3 .*(sim_node|demo/world).py')" -gt 0 ] && { echo "a simulator is already running"; exit 1; }
groups=()
start() { local log=$1; shift; setsid "$@" > "$log" 2>&1 & groups+=($!); }
stop() { kill -INT -- "-$1" 2>/dev/null; }
finish() {
  for g in "${groups[@]:1}"; do stop "$g"; done; sleep 6; stop "${groups[0]}"
  for _ in $(seq 180); do kill -0 "${groups[0]}" "${groups[2]}" "${groups[5]}" 2>/dev/null || break; sleep 1; done      # the hall and both recorders write their files
  for g in "${groups[@]}"; do kill -KILL -- "-$g" 2>/dev/null; done
}
trap finish EXIT
start "$out/world.txt" python3 demo/world.py "$out/world.pkl"; world=${groups[0]}
# everything waits for the hall, so it goes first on the processor: a quarter faster
for robot in zing:42 ming:43; do
  who=${robot%:*}; export ROS_DOMAIN_ID=${robot#*:}
  cp demo/data/map/demo.db "$out/$who.db"
  start "$out/$who.nav.txt" nice -n 5 ros2 launch "$nav/nav.launch.py" mode:=localize sim:=elsewhere db:="$out/$who.db"
  start "$out/$who.rec.txt" nice -n 5 python3 "$nav/record_nav.py" "$out/$who.pkl"
  start "$out/$who.brain.txt" nice -n 5 python3 demo/brain.py "$who"
done
wait "$world"
missing=$(python3 demo/export.py missing "$name") || { echo "not a finished run: $missing"; exit 1; }
