#!/usr/bin/env bash
# End-to-end smoke test against a running lab UI (`docker compose up`).
#
#   docker/smoke_test.sh            # default http://127.0.0.1:5871
#
# Starts the arm simulation through the lab UI's launcher if it is not running yet, then checks:
# the arm becomes ready, it actually moves, the gripper responds, limits are enforced, a full
# experiment completes and writes data, STOP interrupts motion, and the launcher can stop and
# restart the arm.
set -euo pipefail
URL="${LAB_UI_URL:-http://127.0.0.1:${LAB_UI_PORT:-5871}}"
pass() { echo "  PASS  $*"; }
fail() { echo "  FAIL  $*"; exit 1; }
post() { curl -sf -X POST "$URL/api/modules/$1/actions/$2" -H 'content-type: application/json' -d "$3"; }
jget() { python3 -c "import sys,json; d=json.load(sys.stdin); print(eval(sys.argv[1], {'d': d}))" "$1"; }
arm_state() { curl -sf "$URL/api/health" | jget "d['modules'].get('arm')" || echo "down"; }
wait_arm() {   # wait_arm <state> <seconds>
  for _ in $(seq 1 "$2"); do [[ "$(arm_state)" == "$1" ]] && return 0; sleep 1; done
  return 1
}
dump_log() { post system logs '{"profile":"arm_sim","lines":60}' | jget "'\n'.join(d['result']['lines'])" || true; }

echo "Smoke test against $URL"
for _ in $(seq 1 60); do curl -sf "$URL/api/health" >/dev/null && break; sleep 2; done
curl -sf "$URL/api/health" >/dev/null || fail "lab UI not reachable"
pass "lab UI is up"

running=$(curl -sf "$URL/api/state" | jget "d['modules']['system']['status']['processes']['arm_sim']['running']")
if [[ "$running" != "True" ]]; then
  post system start '{"profile":"arm_sim","rviz":false}' >/dev/null || fail "launcher could not start arm_sim"
  pass "launcher started arm_sim"
fi
wait_arm ready 150 || { dump_log; fail "arm not ready: $(arm_state)"; }
pass "arm ready (team's moveit.launch.py, fake hardware)"

post arm move_named '{"name":"home"}' >/dev/null || fail "move home"
pass "arm home"
r=$(post arm move_joints '{"positions":{"Joint_1":0.6,"Joint_3":-0.4}}') || fail "move_joints"
pts=$(echo "$r" | jget "d['result']['trajectory_points']")
[[ "$pts" -gt 1 ]] || fail "trajectory has $pts points"
pass "arm move_joints executed ($pts trajectory points)"
post arm gripper '{"command":"open"}' >/dev/null || fail "gripper open"
post arm gripper '{"command":"percent","percent":50}' >/dev/null || fail "gripper 50 %"
pct=$(curl -sf "$URL/api/state" | jget "round(d['modules']['arm']['telemetry']['gripper.opening_pct'])")
[[ "$pct" -ge 45 && "$pct" -le 55 ]] || fail "gripper at $pct % after 50 % command"
pass "gripper open + 50 % (now $pct %)"
post arm move_joints '{"positions":{"Joint_1":9.0}}' >/dev/null 2>&1 && fail "out-of-limit goal was accepted" || pass "out-of-limit goal rejected"

run=$(curl -sf -X POST "$URL/api/experiments/arm_joint_sweep.yaml/run" | jget "d['run_id']") || fail "start experiment"
for _ in $(seq 1 90); do
  st=$(curl -sf "$URL/api/runs/$run" | jget "d['status']")
  [[ "$st" != "running" ]] && break; sleep 2
done
[[ "$st" == "completed" ]] || fail "experiment $run ended with status $st"
lines=$(curl -sf "$URL/api/runs/$run/files/telemetry.csv" | wc -l)
[[ "$lines" -gt 10 ]] || fail "telemetry.csv has only $lines lines"
pass "experiment $run completed, telemetry.csv: $lines lines"

# STOP must interrupt motion: start a slow move, press STOP after 1.5 s.
post arm move_named '{"name":"home"}' >/dev/null
( post arm move_joints '{"positions":{"Joint_1":2.5},"velocity_scaling":0.05}' >/dev/null 2>&1 || true ) &
sleep 1.5
curl -sf -X POST "$URL/api/stop" >/dev/null || fail "STOP request"
wait
sleep 1
j1=$(curl -sf "$URL/api/state" | jget "d['modules']['arm']['telemetry'].get('Joint_1.pos', float('nan'))")
python3 -c "import sys; sys.exit(0 if float(sys.argv[1]) < 1.5 else 1)" "$j1" \
  && pass "STOP halted the arm early (Joint_1=$j1 rad, target was 2.5)" || fail "arm reached target despite STOP (Joint_1=$j1)"
post arm move_named '{"name":"home"}' >/dev/null || true

# Launcher: stop the arm (all its nodes must go away), then start it again.
post system stop '{"profile":"arm_sim"}' >/dev/null || fail "launcher stop"
wait_arm unavailable 30 || fail "arm still $(arm_state) after stopping arm_sim"
pass "launcher stopped arm_sim (arm unavailable)"
post system start '{"profile":"arm_sim","rviz":false}' >/dev/null || fail "launcher restart"
wait_arm ready 150 || { dump_log; fail "arm not ready after restart: $(arm_state)"; }
post arm move_joints '{"positions":{"Joint_2":0.3}}' >/dev/null || fail "move after restart"
pass "launcher restarted arm_sim and the arm moves again"
post arm move_named '{"name":"home"}' >/dev/null || true
echo "ALL SMOKE TESTS PASSED"
