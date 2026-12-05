#!/bin/bash
# Full test pass: build, unit tests, GSNet server, detector node, MoveIt executor.
#
#   scripts/run_all_tests.sh                 # everything (needs the gsnet conda env + GPU)
#   SKIP_GSNET_BUILD=1 scripts/run_all_tests.sh   # don't re-run 02_build_gsnet_ext.sh
#
# Logs and JSON results go to $TEST_OUT (default /tmp/gsnet_itest).
# Run it from a shell WITHOUT the conda env active (ROS needs the system Python).
# (no "set -u": ROS setup.bash references unset variables)
WS=$(cd "$(dirname "$0")/.." && pwd)
OUT=${TEST_OUT:-/tmp/gsnet_itest}
rm -rf "$OUT" && mkdir -p "$OUT"
EX=$WS/third_party/graspness/doc/example_data
SERVER=$WS/src/gsnet_grasp/server/gsnet_server.py
CHECK="python3 $WS/scripts/itest/check.py"
PORT=50071
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-91}
export RCUTILS_COLORIZED_OUTPUT=0
CAM=(-p parent_frame:=world -p "xyz:=[0.25,0.0,0.65]" -p "rpy:=[3.14159265,0.0,0.0]")
RESULTS=()
PIDS=()

if [ -n "${CONDA_PREFIX:-}" ]; then echo "deactivate conda first (ROS needs the system python)"; exit 2; fi
source /opt/ros/jazzy/setup.bash

# ------------------------------------------------------------------ helpers
record() {  # record PASS|FAIL name detail
  RESULTS+=("$1|$2|$3")
  printf '  [%s] %s  %s\n' "$1" "$2" "$3"
}
expect() {  # expect name json_file python_expr   (r = parsed JSON)
  local name=$1 file=$2 expr=$3 out
  out=$(python3 - "$file" "$expr" <<'EOF'
import json, sys
try:
    r = json.loads(open(sys.argv[1]).read().strip().splitlines()[-1])
except Exception as e:
    print(f"FAIL|no JSON ({e})"); sys.exit()
try:
    ok = eval(sys.argv[2], {"r": r, "all": all, "any": any, "abs": abs, "len": len, "sorted": sorted})
except Exception as e:
    ok = False
    r = {"eval_error": repr(e), **r}
detail = {k: r.get(k) for k in ("success", "message", "error", "count", "latency_s", "eval_error") if k in r}
if "grasps" in r:
    detail["n_grasps"] = len(r["grasps"])
print(("PASS" if ok else "FAIL") + "|" + json.dumps(detail, ensure_ascii=False)[:300])
EOF
)
  record "${out%%|*}" "$name" "${out#*|}"
}
check_cmd() {  # check_cmd name command...
  local name=$1; shift
  if "$@" >"$OUT/$name.cmd.log" 2>&1; then record PASS "$name" ""; else record FAIL "$name" "see $OUT/$name.cmd.log"; fi
}
bg() {  # bg logname command...   (own process group, killed by stop_all)
  local log=$1; shift
  setsid bash -c "$*" >"$OUT/$log.log" 2>&1 &
  PIDS+=($!)
}
stop_all() {
  for p in "${PIDS[@]}"; do kill -TERM -- -"$p" 2>/dev/null; done
  sleep 1
  for p in "${PIDS[@]}"; do kill -KILL -- -"$p" 2>/dev/null; done
  PIDS=()
  sleep 1
}
stop_server() { [ -n "${SERVER_PGID:-}" ] && kill -TERM -- -"$SERVER_PGID" 2>/dev/null; SERVER_PGID=; }
trap 'stop_all; stop_server' EXIT
wait_for() {  # wait_for logname pattern seconds
  local i
  for ((i = 0; i < $3 * 2; i++)); do grep -qE "$2" "$OUT/$1.log" 2>/dev/null && return 0; sleep 0.5; done
  return 1
}
detector() {  # detector logname extra ros-args...
  local log=$1; shift
  bg "$log" "ros2 run gsnet_grasp grasp_detector --ros-args -p target_frame:=world $*"
  wait_for "$log" "grasp_detector ready" 20
}
replay() { bg replay "ros2 run gsnet_grasp depth_replay --ros-args -p depth_png:=$EX/depth.png"; sleep 2; }
camtf() { bg camtf "ros2 run gsnet_grasp camera_pose_tf --ros-args ${CAM[*]}"; sleep 1; }

# ------------------------------------------------------------------ 1. build + unit tests
echo "== 1. build + unit tests"
cd "$WS"
rm -rf build install log
check_cmd build_clean colcon build --symlink-install
source "$WS/install/setup.bash"
colcon test --packages-select gsnet_grasp >"$OUT/colcon_test.log" 2>&1
# a run that collects 0 tests must not count as a pass
if colcon test-result --all --verbose >"$OUT/colcon_test_result.log" 2>&1 \
   && ! grep -qE "Summary: 0 tests" "$OUT/colcon_test_result.log"; then
  record PASS unit_tests "$(grep -E 'Summary' "$OUT/colcon_test_result.log")"
else
  record FAIL unit_tests "$(grep -E 'Summary' "$OUT/colcon_test_result.log") (see colcon_test_result.log)"
fi

if [ -z "${SKIP_GSNET_BUILD:-}" ]; then
  # idempotent re-run: patches must be detected as applied, extensions rebuilt, imports OK
  check_cmd gsnet_build_script_rerun bash -c "'$WS/scripts/02_build_gsnet_ext.sh' >'$OUT/gsnet_build.log' 2>&1 && grep -q '^BUILD_DONE' '$OUT/gsnet_build.log'"
fi

# ------------------------------------------------------------------ 2. GSNet server (no ROS)
echo "== 2. GSNet server"
setsid bash -c "source ~/miniforge3/etc/profile.d/conda.sh && conda activate gsnet && cd ~ && exec python $SERVER --port $PORT" >"$OUT/server.log" 2>&1 &
SERVER_PGID=$!
if wait_for server "listening|Traceback" 120 && grep -q listening "$OUT/server.log"; then
  record PASS server_start "$(grep -oE 'on cuda:0|warm-up done in [0-9.]+ s' "$OUT/server.log" | tr '\n' ' ')"
else
  record FAIL server_start "see $OUT/server.log"
fi
GPY="bash -c 'source ~/miniforge3/etc/profile.d/conda.sh && conda activate gsnet && cd ~ && python"
for k in a b; do
  eval "$GPY $WS/src/gsnet_grasp/server/example_client.py --port $PORT --save $OUT/example_$k.npy'" >"$OUT/example_$k.log" 2>&1
done
python3 - "$OUT" >"$OUT/example.json" <<'EOF'
import json, sys, numpy as np
o = sys.argv[1]
try:
    a, b = np.load(f"{o}/example_a.npy"), np.load(f"{o}/example_b.npy")
    log = open(f"{o}/example_a.log").read()
    R = a[:, 4:13].reshape(-1, 3, 3)
    print(json.dumps({
        "n": len(a), "sorted": bool(np.all(np.diff(a[:, 0]) <= 1e-6)),
        "all_in_bbox": log.count("in_cloud_bbox=True") == len(a),
        "max_width": float(a[:, 1].max()), "min_score": float(a[:, 0].min()),
        "orthonormal": bool(np.allclose(R @ R.transpose(0, 2, 1), np.eye(3), atol=1e-3)),
        "top_shift_m": float(np.linalg.norm(a[0, 13:16] - b[0, 13:16])),
        "rt_ms": [int(s.split(" in ")[1].split(" ms")[0]) for s in
                  [l for l in open(f"{o}/example_b.log") if "grasps in" in l]][:1]}))
except Exception as e:
    print(json.dumps({"error": repr(e)}))
EOF
expect server_example_scene "$OUT/example.json" 'r["n"] == 10 and r["sorted"] and r["all_in_bbox"] and r["orthonormal"] and r["max_width"] <= 0.1 + 1e-6 and r["min_score"] > 0'
expect server_repeatable_top_grasp "$OUT/example.json" 'r["top_shift_m"] < 0.02'
expect server_warm_latency "$OUT/example.json" 'r["rt_ms"][0] < 2000'

python3 - "$WS/src/gsnet_grasp" "$PORT" >"$OUT/server_errors.json" <<'EOF'
import json, socket, struct, sys
import numpy as np
sys.path.insert(0, sys.argv[1]); port = int(sys.argv[2])
from gsnet_grasp import protocol
res = {}
r = protocol.request("127.0.0.1", port, 30, foo=np.int32(1))          # missing "cloud"
res["missing_cloud_error"] = "error" in r
with socket.create_connection(("127.0.0.1", port), timeout=10) as s:   # absurd length header
    s.sendall(struct.pack(">Q", 1 << 40))
    try:
        res["huge_msg_reply"] = "error" in protocol.recv_msg(s)
    except Exception as e:
        res["huge_msg_reply"] = f"closed: {type(e).__name__}"
cloud = np.random.default_rng(0).uniform([-0.1, -0.1, 0.3], [0.1, 0.1, 0.5], (15000, 3)).astype(np.float32)
r = protocol.request("127.0.0.1", port, 60, cloud=cloud, max_grasps=np.int32(5))
res["alive_after_errors"] = "grasps" in r
print(json.dumps(res))
EOF
expect server_bad_requests "$OUT/server_errors.json" 'r["missing_cloud_error"] and r["huge_msg_reply"] is True and r["alive_after_errors"]'

# ------------------------------------------------------------------ 3. detector node
echo "== 3. detector node"
camtf; replay
detector det_mock -p backend:=mock
$CHECK detect --max 3 >"$OUT/det_mock.json" 2>"$OUT/det_mock.err"
expect det_mock_basic "$OUT/det_mock.json" 'r["success"] and len(r["grasps"]) == 3 and all(g["frame"] == "world" for g in r["grasps"])'
expect det_mock_tool_points_down "$OUT/det_mock.json" 'all(abs(g["z_axis"][2] + 1) < 1e-6 for g in r["grasps"])'
expect det_mock_topics "$OUT/det_mock.json" 'r["posearray_len"] == 3 and r["posearray_frame"] == "world" and r["markers_added"] == 3'
expect det_mock_sorted "$OUT/det_mock.json" '[g["score"] for g in r["grasps"]] == sorted([g["score"] for g in r["grasps"]], reverse=True)'
$CHECK detect --max 0 >"$OUT/det_mock_default.json" 2>&1
expect det_default_max_grasps "$OUT/det_mock_default.json" 'r["success"] and len(r["grasps"]) == 10'
stop_all

camtf; replay
detector det_remote -p backend:=remote -p server_port:=$PORT -p mask_image:=$EX/workspace_mask.png -p max_width:=0.08
$CHECK detect --max 5 >"$OUT/det_remote.json" 2>&1
expect det_gsnet_basic "$OUT/det_remote.json" 'r["success"] and 1 <= len(r["grasps"]) <= 5 and all(g["frame"] == "world" for g in r["grasps"])'
expect det_gsnet_width_filter "$OUT/det_remote.json" 'all(g["width"] <= 0.08 + 1e-6 for g in r["grasps"]) and "wider than max_width" in r["message"]'
expect det_gsnet_sorted "$OUT/det_remote.json" '[g["score"] for g in r["grasps"]] == sorted([g["score"] for g in r["grasps"]], reverse=True)'
# camera at z=0.65 looking down, scene 0.30-0.45 m away -> grasps 0.2-0.35 m above the world origin
expect det_gsnet_positions "$OUT/det_remote.json" 'all(0.1 < g["p"][2] < 0.45 and abs(g["p"][1]) < 0.4 for g in r["grasps"])'
expect det_gsnet_latency "$OUT/det_remote.json" 'r["latency_s"] < 3.0'
stop_all

camtf; replay
detector det_cont -p backend:=mock -p continuous_rate:=2.0
$CHECK count --secs 3 >"$OUT/det_cont.json" 2>&1
expect det_continuous_mode "$OUT/det_cont.json" 'r["count"] >= 4'
stop_all

camtf
detector det_nodata -p backend:=mock
$CHECK detect >"$OUT/det_nodata.json" 2>&1
expect err_no_depth_yet "$OUT/det_nodata.json" 'not r["success"] and "no depth image" in r["message"]'
replay; sleep 1
kill -TERM -- -"${PIDS[-1]}" 2>/dev/null; unset 'PIDS[-1]'; sleep 3     # replay stops -> frames go stale
$CHECK detect >"$OUT/det_stale.json" 2>&1
expect err_stale_frame "$OUT/det_stale.json" 'not r["success"] and "old" in r["message"]'
stop_all

replay
detector det_notf -p backend:=mock -p target_frame:=no_such_frame
$CHECK detect >"$OUT/det_notf.json" 2>&1
expect err_missing_tf "$OUT/det_notf.json" 'not r["success"] and "unavailable" in r["message"]'
stop_all

camtf; replay
detector det_empty -p backend:=mock -p z_max:=0.05
$CHECK detect >"$OUT/det_empty.json" 2>&1
expect err_empty_workspace "$OUT/det_empty.json" 'not r["success"] and "valid points" in r["message"]'
stop_all

camtf; replay
detector det_noserver -p backend:=remote -p server_port:=50999
$CHECK detect >"$OUT/det_noserver1.json" 2>&1
$CHECK detect >"$OUT/det_noserver2.json" 2>&1
expect err_server_down "$OUT/det_noserver1.json" 'not r["success"] and "Connection" in r["message"]'
expect err_node_survives "$OUT/det_noserver2.json" 'not r["success"] and "Connection" in r["message"]'
stop_all

# hand-eye matrix from the course's calibrate.py
CP=$WS/third_party/graspness/real/cam_pose/camera_pose.txt
bg camtf_file "ros2 run gsnet_grasp camera_pose_tf --ros-args -p camera_pose_file:=$CP -p parent_frame:=base_link"
$CHECK tf --parent base_link --child camera_color_optical_frame >"$OUT/camtf_file.json" 2>&1
python3 - "$OUT/camtf_file.json" "$CP" >"$OUT/camtf_cmp.json" <<'EOF'
import json, sys, numpy as np
r = json.loads(open(sys.argv[1]).read().strip().splitlines()[-1])
if "T" not in r:
    print(json.dumps(r)); sys.exit()
T, F = np.array(r["T"]), np.loadtxt(sys.argv[2])
print(json.dumps({"max_abs_diff": float(np.abs(T - F).max())}))
EOF
expect camera_pose_file_tf "$OUT/camtf_cmp.json" 'r["max_abs_diff"] < 2e-3'
stop_all

# ------------------------------------------------------------------ 4. MoveIt executor (simulated Panda)
echo "== 4. executor"
demo() {  # demo logname launch-args...
  local log=$1; shift
  bg "$log" "ros2 launch gsnet_grasp_executor panda_demo.launch.py rviz:=false $*"
  wait_for "$log" "grasp_executor ready" 60 && sleep 2
}
demo demo_mock backend:=mock
for i in 1 2 3; do $CHECK pick --timeout 120 >"$OUT/pick_mock_$i.json" 2>&1; done
for i in 1 2 3; do expect "pick_mock_run$i" "$OUT/pick_mock_$i.json" 'r["success"] and "picked with grasp" in r["message"]'; done
pkill -f "lib/gsnet_grasp/grasp_detector" ; sleep 2                      # detector disappears
$CHECK pick --timeout 30 >"$OUT/pick_nodetector.json" 2>&1
expect pick_detector_missing "$OUT/pick_nodetector.json" 'not r["success"] and "not available" in r["message"]'
stop_all

demo demo_planonly backend:=mock execute:=false
$CHECK pick --timeout 120 >"$OUT/pick_planonly.json" 2>&1
expect pick_plan_only "$OUT/pick_planonly.json" 'r["success"] and "[plan only]" in r["message"]'
stop_all

demo demo_frame backend:=mock target_frame:=panda_link0
$CHECK pick --timeout 60 >"$OUT/pick_frame.json" 2>&1
expect pick_frame_mismatch "$OUT/pick_frame.json" 'not r["success"] and "in the wrong frame" in r["message"] and "0 unreachable" in r["message"]'
stop_all

demo demo_gsnet backend:=remote server_port:=$PORT
for i in 1 2; do $CHECK pick --timeout 180 >"$OUT/pick_gsnet_$i.json" 2>&1; done
for i in 1 2; do expect "pick_real_gsnet_run$i" "$OUT/pick_gsnet_$i.json" 'r["success"] and "picked with grasp" in r["message"]'; done
stop_all
stop_server

# ------------------------------------------------------------------ summary
echo
echo "================ SUMMARY ================"
np=0; nf=0
for r in "${RESULTS[@]}"; do
  IFS='|' read -r st name detail <<<"$r"
  printf '%-4s %-30s %s\n' "$st" "$name" "$detail"
  [ "$st" = PASS ] && np=$((np + 1)) || nf=$((nf + 1))
done
echo "-----------------------------------------"
echo "PASS $np   FAIL $nf   (logs: $OUT)"
exit $nf
