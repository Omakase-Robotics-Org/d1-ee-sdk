#!/usr/bin/env bash
# The committed layout files are the frozen version 1 of each contract: their
# SHA-256 must equal the hash the contract crate pins (LAYOUT_SHA256), which
# d1-firmwared and every provider compile against. A layout change is a new
# contract major (spec §6), never an edit of a version-1 file.
set -euo pipefail
cd "$(dirname "$0")/.."
status=0
check() {
  local file=$1 source=$2
  local pinned actual
  pinned=$(sed -n 's/^pub const LAYOUT_SHA256: &str = "\([0-9a-f]\{64\}\)";$/\1/p' "$source")
  actual=$(sha256sum "$file" | cut -d' ' -f1)
  if [[ -z "$pinned" ]]; then
    echo "FAIL $source pins no LAYOUT_SHA256"
    status=1
  elif [[ "$pinned" != "$actual" ]]; then
    echo "FAIL $file sha256 $actual, $source pins $pinned"
    status=1
  else
    echo "ok   $file $actual"
  fi
}
check spec/end_effector.shm/1.layout.json crates/d1fw-ee-shm-contract/src/layout.rs
check spec/flange_bus.shm/1.layout.json crates/d1fw-ee-shm-contract/src/flange/layout.rs
# The arm contracts pin their four layouts in one module, one constant each.
check_arm() {
  local file=$1 name=$2 source=crates/d1fw-arm-shm-contract/src/layout.rs
  local pinned actual
  pinned=$(sed -n "/^pub const ${name}_LAYOUT_SHA256: &str =\$/{n;s/^ *\"\([0-9a-f]\{64\}\)\";\$/\1/p}" "$source")
  actual=$(sha256sum "$file" | cut -d' ' -f1)
  if [[ -z "$pinned" ]]; then
    echo "FAIL $source pins no ${name}_LAYOUT_SHA256"
    status=1
  elif [[ "$pinned" != "$actual" ]]; then
    echo "FAIL $file sha256 $actual, $source pins $pinned"
    status=1
  else
    echo "ok   $file $actual"
  fi
}
check_arm spec/arm_feedback.shm/1.layout.json FEEDBACK
check_arm spec/arm_status.shm/1.layout.json STATUS
check_arm spec/arm_events.shm/1.layout.json EVENTS
check_arm spec/arm_command.shm/1.layout.json COMMAND
# The direct command lane pins its layout as LANE_LAYOUT_SHA256, on the line
# after the declaration.
lane_source=crates/d1fw-ee-lane/src/layout.rs
lane_pinned=$(sed -n '/^pub const LANE_LAYOUT_SHA256: &str =$/{n;s/^ *"\([0-9a-f]\{64\}\)";$/\1/p}' "$lane_source")
lane_actual=$(sha256sum spec/end_effector_lane.shm/1.layout.json | cut -d' ' -f1)
if [[ -z "$lane_pinned" ]]; then
  echo "FAIL $lane_source pins no LANE_LAYOUT_SHA256"
  status=1
elif [[ "$lane_pinned" != "$lane_actual" ]]; then
  echo "FAIL spec/end_effector_lane.shm/1.layout.json sha256 $lane_actual, $lane_source pins $lane_pinned"
  status=1
else
  echo "ok   spec/end_effector_lane.shm/1.layout.json $lane_actual"
fi
# The calibration contract pins its layout as CALIBRATION_LAYOUT_SHA256, on
# the line after the declaration.
cal_source=crates/d1fw-ee-calibration/src/layout.rs
cal_pinned=$(sed -n '/^pub const CALIBRATION_LAYOUT_SHA256: &str =$/{n;s/^ *"\([0-9a-f]\{64\}\)";$/\1/p}' "$cal_source")
cal_actual=$(sha256sum spec/end_effector_calibration.shm/1.layout.json | cut -d' ' -f1)
if [[ -z "$cal_pinned" ]]; then
  echo "FAIL $cal_source pins no CALIBRATION_LAYOUT_SHA256"
  status=1
elif [[ "$cal_pinned" != "$cal_actual" ]]; then
  echo "FAIL spec/end_effector_calibration.shm/1.layout.json sha256 $cal_actual, $cal_source pins $cal_pinned"
  status=1
else
  echo "ok   spec/end_effector_calibration.shm/1.layout.json $cal_actual"
fi
exit "$status"
