#!/usr/bin/env bash
# Local and CI share this non-driving Humble check. Start in a fresh shell.
set -eo pipefail
repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-2}"

cd "$repo"
python3 tools/audit_repo_hygiene.py
for script in robot/*.sh robot/scripts/*.sh sim/*.sh sim/scripts/*.sh; do
  bash -n "$script"
done

# Don't read another checkout's build/ or stale test results.
ws=$(mktemp -d "${TMPDIR:-/tmp}/wheeltec-check.XXXXXXXX")
echo "Check workspace (kept on failure): $ws"
export ROS_HOME="$ws/ros" ROS_LOG_DIR="$ws/ros/log"
(
  cd "$ws"
  # colcon treats an unknown --packages-select as a warning and can exit 0.
  packages=(wheeltec_slam wheeltec_fusion wheeltec_explore)
  found=$(colcon list --base-paths "$repo/src" --names-only)
  for pkg in "${packages[@]}"; do
    grep -Fxq "$pkg" <<< "$found" || { echo "Not discovered: $pkg" >&2; exit 1; }
  done
  args=(--base-paths "$repo/src" --packages-select "${packages[@]}")
  colcon build "${args[@]}" --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
  colcon test "${args[@]}" --return-code-on-test-failure || { colcon test-result --verbose; exit 1; }
  colcon test-result --all --verbose
  for pkg in "${packages[@]}"; do
    results=$(colcon test-result --test-result-base "build/$pkg" --all)
    grep -Eq '^Summary: [1-9][0-9]* tests?,' <<< "$results" || {
      echo "No tests for $pkg: $results" >&2; exit 1;
    }
  done
)
python3 -m pytest -q -p no:cacheprovider robot/tests web/backend sim/eval
rm -rf -- "$ws"
