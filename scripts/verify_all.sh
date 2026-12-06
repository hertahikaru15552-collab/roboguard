#!/usr/bin/env bash
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
cd "$root"
logs="$root/artifacts/stage5"
mkdir -p "$logs"
case "$*" in
    "") replay=0 ;;
    "--replay") replay=1 ;;
    *) printf 'Usage: %s [--replay]\n' "$0" >&2; exit 2 ;;
esac
jobs=${RG_JOBS:-4}
sdk=${MUJOCO_ROOT:-"$HOME/opt/mujoco-4.0.1"}
export OPENBLAS_NUM_THREADS=1
if [[ ! -x .venv/bin/python ]]; then
    python3.10 -m venv --without-pip --system-site-packages .venv
fi
py="$root/.venv/bin/python"
"$py" -c 'import numpy, scipy, pytest, yaml, sys; assert sys.version_info[:2] == (3, 10); print("Python", sys.version.split()[0])'

capture() {
    local file=$1
    shift
    if ! "$@" > "$file" 2>&1; then
        cat "$file" >&2
        return 1
    fi
}
warnings() {
    if grep -Ein '(^|[[:space:]])warning:|\[(WARN|WARNING)\]|CMake (Deprecation )?Warning|warning [A-Z]+[0-9]+:' "$@"; then
        printf 'Warning found in build logs\n' >&2
        return 1
    fi
}
for mode in Debug Release; do
    out="$root/build-$mode"
    capture "$logs/configure-$mode.txt" cmake -S . -B "$out" -DCMAKE_BUILD_TYPE="$mode" \
        -DBUILD_TESTING=ON -DROBOGUARD_BUILD_PYTHON=ON -DROBOGUARD_BUILD_UR5E=ON \
        -DROBOGUARD_BUILD_GO2=ON -DMUJOCO_ROOT="$sdk" -DPython_EXECUTABLE="$py"
    capture "$logs/build-$mode.txt" cmake --build "$out" --clean-first --parallel "$jobs"
    warnings "$logs/configure-$mode.txt" "$logs/build-$mode.txt"
    printf '%s clean build: 0 warnings\n' "$mode"
    capture "$logs/ctest-$mode.txt" ctest --test-dir "$out" -V --output-on-failure
    grep -E 'steps=10000 dof=32 new_calls=0 malloc_family_calls=0 eigen_malloc_allowed=0|seed=[0-9]+ frames=2000|global_max_abs_error_Nm=|100% tests passed' "$logs/ctest-$mode.txt"
    grep -Fq 'steps=10000 dof=32 new_calls=0 malloc_family_calls=0 eigen_malloc_allowed=0' "$logs/ctest-$mode.txt"
    grep -q 'global_max_abs_error_Nm=' "$logs/ctest-$mode.txt"
    grep -q 'frames=2000' "$logs/ctest-$mode.txt"
done
ur_binary="$root/build-Release/adapters/ur5e_mujoco/ur5e_trial"
go_binary="$root/build-Release/go2_trial"
capture "$logs/pytest.txt" env PYTHONPATH="$root/build-Release" ROBOGUARD_TRIAL="$ur_binary" \
    GO2_TRIAL="$go_binary" "$py" -m pytest -q -p no:cacheprovider telemetry/tests chaos/tests adapters/go2_ros2/tests
cat "$logs/pytest.txt"

ros_build() (
    set +u
    source /opt/ros/humble/setup.bash
    set -u
    local dir="$root/build-stage5/ros"
    MAKEFLAGS="-j$jobs" colcon --log-base "$dir/log" build --base-paths adapters/go2_ros2 \
        --build-base "$dir/build" --install-base "$dir/install" --event-handlers console_direct+ \
        --cmake-clean-first --cmake-args -DCMAKE_BUILD_TYPE=Release -DMUJOCO_ROOT="$sdk" \
        -DRG_BUILD_DIR="$root/build-Release" -DPython3_EXECUTABLE=/usr/bin/python3
)
capture "$logs/colcon.txt" ros_build
warnings "$logs/colcon.txt"
grep -E 'Finished <<<|Summary:' "$logs/colcon.txt"
printf 'ROS 2 Humble clean build: 0 warnings\n'

if [[ "$replay" == 1 ]]; then
    for profile in ur5e go2; do
        experiment="$root/build-stage5/matrix/$profile"
        case "$profile" in
            ur5e) verify=adapters.ur5e_mujoco.verify_replay ;;
            go2) verify=adapters.go2_ros2.verify ;;
        esac
        capture "$logs/matrix-$profile.txt" "$py" -m chaos.runner --profile "$profile" \
            --workers "$jobs" --output "$experiment"
        capture "$logs/replay-$profile.txt" "$py" -m "$verify" --workers "$jobs" --output "$experiment"
        grep '^native trials:' "$logs/matrix-$profile.txt"
        grep '^native_replays=' "$logs/replay-$profile.txt"
    done
    "$py" - <<'CHECK'
from pathlib import Path
import json
for model, stage in (("ur5e","stage3_ur5e"),("go2","stage4_go2")):
    def results(path):
        return json.loads((path/"summary.json").read_text())["results"]
    original = results(Path("artifacts")/stage)
    if results(Path("build-stage5/matrix")/model) != original:
        raise ValueError(f"reproduced {model} summary differs from accepted data")
    print(f"{model}: {len(original)} reproduced summaries match archived measurements")
CHECK
fi
# A fresh checkout contains compact results. Reproduce missing high-rate source files locally.
"$py" - <<'PY'
from web_report.build_report import ROOT, STAGES, CASES, MODES
from pathlib import Path
import subprocess, tempfile
for model, task, condition in CASES:
    binary = ROOT/("build-Release/go2_trial" if model == "Go2" else "build-Release/adapters/ur5e_mujoco/ur5e_trial")
    for mode in MODES:
        folder = STAGES[model]/"runs"/f"{task}--{condition}--{mode}"
        names = ["telemetry.csv"] + (["wrench.csv"] if task == "tilted_wipe" else [])
        missing = [name for name in names if not (folder/name).is_file()]
        if missing:
            with tempfile.TemporaryDirectory(dir=folder) as tmp:
                subprocess.run([binary, folder/"trial.json", tmp], check=True)
                for name in missing:
                    (Path(tmp)/name).replace(folder/name)
            print("Replayed missing source:", folder.name, *missing)
PY
"$py" web_report/build_report.py
"$py" web_report/check_report.py
nodebin=$(command -v node || command -v node.exe || true)
browser=""
convert() { printf '%s' "$1"; }
if [[ "$nodebin" == *.exe ]]; then
    convert() { wslpath -w "$1"; }
    for candidate in '/mnt/c/Program Files/Google/Chrome/Application/chrome.exe' \
                     '/mnt/c/Program Files (x86)/Microsoft/Edge/Application/msedge.exe'; do
        if [[ -f "$candidate" ]]; then browser=$(convert "$candidate"); break; fi
    done
else
    browser=$(command -v chromium || command -v chromium-browser || command -v google-chrome || true)
fi
if [[ -n "$nodebin" ]]; then
    for file in web_report/dist/*.js; do "$nodebin" --check "$(convert "$root/$file")"; done
    printf 'JavaScript syntax: %s OK\n' "$("$nodebin" --version | tr -d '\r')"
fi
if [[ -n "$nodebin" && -n "$browser" ]]; then
    "$nodebin" "$(convert "$root/scripts/check_browser.mjs")" "$(convert "$root/web_report/dist")" "$browser"
elif [[ -n "$browser" ]]; then
    "$browser" --headless --no-sandbox --disable-gpu --dump-dom "file://$root/web_report/dist/index.html" \
        >"$logs/browser-dom.txt" 2>"$logs/browser-stderr.txt"
    grep -q 'id="preview"' "$logs/browser-dom.txt"
    printf 'Headless Chromium: overview loaded\n'
elif [[ -n "$nodebin" ]]; then
    "$nodebin" - "$(convert "$root/web_report/dist")" <<'NODE'
const fs = require("node:fs"), path = require("node:path"), vm = require("node:vm");
const context = vm.createContext({ document: { querySelector() { return {}; } } });
context.window = context;
for (const name of ["snapshot","ui","charts","views"]) {
    vm.runInContext(fs.readFileSync(path.join(process.argv[2],name+".js"),"utf8"),context);
}
if (Object.keys(context.RG.views).length !== 5) throw Error("view registration failed");
console.log("Node: data and five views loaded; Chromium unavailable for interaction tests");
NODE
else
    printf 'JavaScript validation needs Node or headless Chromium\n' >&2
    exit 1
fi
printf 'Full logs: artifacts/stage5/\n'
