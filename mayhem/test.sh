#!/usr/bin/env bash
# mayhem/test.sh — RUNS the functional oracle mayhem/build.sh built with normal flags
# (mayhem/harnesses/oracle.cpp: known-answer checks on RobotModel construction from URDF+SRDF, the
# .scene geometry parser and its save/load round trip, and the distance-field stream reader against
# upstream's moveit_core/test_small.df). Each check prints PASS/FAIL; a check that never reports
# (e.g. the program was neutered) counts as failed.
set -uo pipefail
[ -n "${SOURCE_DATE_EPOCH:-}" ] || unset SOURCE_DATE_EPOCH
cd "$SRC"

emit_ctrf() {
  local tool="$1" passed="$2" failed="$3" skipped="${4:-0}" pending="${5:-0}" other="${6:-0}"
  local tests=$(( passed + failed + skipped + pending + other ))
  cat > "${CTRF_REPORT:-$SRC/ctrf-report.json}" <<JSON
{
  "results": {
    "tool": { "name": "$tool" },
    "summary": {
      "tests": $tests,
      "passed": $passed,
      "failed": $failed,
      "pending": $pending,
      "skipped": $skipped,
      "other": $other
    }
  }
}
JSON
  printf 'CTRF {"results":{"tool":{"name":"%s"},"summary":{"tests":%d,"passed":%d,"failed":%d,"pending":%d,"skipped":%d,"other":%d}}}\n' \
    "$tool" "$tests" "$passed" "$failed" "$pending" "$skipped" "$other"
  [ "$failed" -eq 0 ]
}

EXPECTED=(robot_model_parses robot_model_name robot_model_variable_count robot_model_has_arm_group
          robot_model_link_count robot_state_fk_tool_z robot_model_rejects_bad_srdf
          scene_load_good scene_name scene_has_objects scene_box_dimensions_and_pose scene_object_color
          scene_round_trip scene_rejects_malformed scene_rejects_empty
          msg_apply_diff msg_robot_state_positions msg_world_object msg_export msg_remove_object
          df_read_from_stream df_read_header df_round_trip df_obstacle_survives_round_trip)

ORACLE=mayhem/build-fuzz/oracle
if [ ! -x "$ORACLE" ]; then
  echo "test.sh: $ORACLE missing — run mayhem/build.sh first" >&2
  emit_ctrf "moveit-oracle" 0 "${#EXPECTED[@]}"
  exit 1
fi

out=$("$ORACLE" moveit_core/test_small.df 2>/dev/null); rc=$?
echo "$out"
passed=0; failed=0
for t in "${EXPECTED[@]}"; do
  if grep -qx "PASS $t" <<<"$out"; then passed=$((passed+1)); else echo "not passed: $t"; failed=$((failed+1)); fi
done
if [ "$rc" -ne 0 ] && [ "$failed" -eq 0 ]; then failed=1; fi
emit_ctrf "moveit-oracle" "$passed" "$failed"
