#!/usr/bin/env bash
set -euo pipefail

BUILD_ONLY=0
for arg in "$@"; do
    case "$arg" in
        --build-only) BUILD_ONLY=1 ;;
        *)
            echo "ERROR: unknown argument: $arg" >&2
            exit 2
            ;;
    esac
done

REPO_ROOT="${REPO_ROOT:-/work}"
BENCH_ROOT="$REPO_ROOT/benchmark"
SCRATCH="$REPO_ROOT/.tmp/benchmark"
export BENCH_SCRATCH_DIR="$SCRATCH"
export TMPDIR="$SCRATCH/tmp"
export TEMP="$TMPDIR"
export TMP="$TMPDIR"
export CARGO_HOME="$SCRATCH/cargo_home"
export CARGO_TARGET_DIR="$SCRATCH/cargo_target"

BUILD_DIR="$SCRATCH/build"
GEN_DIR="$SCRATCH/gen"
MSG_GEN_ROOT="$GEN_DIR/msgs"
SOCK_DIR="$SCRATCH/s"
S3_DIR="$SCRATCH/s3"
IOX2_ROOT="$SCRATCH/iox2"
ROS2_WS="$SCRATCH/ros2_ws"
RESULTS_DIR="$BENCH_ROOT/results"

mkdir -p "$TMPDIR" "$BUILD_DIR" "$GEN_DIR" "$MSG_GEN_ROOT/miniawarch/comm/msg" \
    "$SOCK_DIR" "$S3_DIR" "$IOX2_ROOT" "$ROS2_WS" "$RESULTS_DIR" "$CARGO_HOME"

if [[ -f /root/.cargo/config.toml && ! -f "$CARGO_HOME/config.toml" ]]; then
    cp /root/.cargo/config.toml "$CARGO_HOME/config.toml"
fi

FLATC_BIN="$(command -v flatc)"
export FLATC_BIN
FB_INC_DIR="/usr/local/include"
if [[ ! -d "$FB_INC_DIR/flatbuffers" ]]; then
    FB_INC_DIR="/usr/include"
fi

ARCH="$(uname -m)"
if [[ "$ARCH" == "aarch64" || "$ARCH" == "arm64" ]]; then
    CPU_FLAG="-mcpu=native"
else
    CPU_FLAG="-march=native"
fi

echo "=== [1/6] Collecting environment and host quietness metadata ==="
python3 "$BENCH_ROOT/generate_report.py" --collect-env --repo-root "$REPO_ROOT"

echo "=== [2/6] Generating FlatBuffers schemas & compiling miniAWARCH + OS baselines ==="
TRAITS_GEN="$BUILD_DIR/fbs_traits_gen"
g++ -std=c++20 -O2 -Wall -Wextra -Werror -isystem "$FB_INC_DIR" \
    "$REPO_ROOT/tools/fbs_traits_gen.cpp" -o "$TRAITS_GEN"

# Built-in Log message
"$FLATC_BIN" --cpp --gen-object-api --gen-name-strings \
    -o "$MSG_GEN_ROOT/miniawarch/comm/msg" "$REPO_ROOT/include/miniawarch/comm/msg/log.fbs"
"$FLATC_BIN" -b --schema --bfbs-filenames "$REPO_ROOT" \
    -o "$GEN_DIR" "$REPO_ROOT/include/miniawarch/comm/msg/log.fbs"
"$TRAITS_GEN" \
    --bfbs "$GEN_DIR/log.bfbs" \
    --source "include/miniawarch/comm/msg/log.fbs" \
    --generated-header "log_generated.h" \
    --output "$MSG_GEN_ROOT/miniawarch/comm/msg/log_traits.hpp"

# Benchmark NestedFrame message
"$FLATC_BIN" --cpp --gen-object-api --gen-name-strings \
    -o "$GEN_DIR" "$BENCH_ROOT/fbs/bench_nested.fbs"
"$FLATC_BIN" -b --schema --bfbs-filenames "$REPO_ROOT" \
    -o "$GEN_DIR" "$BENCH_ROOT/fbs/bench_nested.fbs"
"$TRAITS_GEN" \
    --bfbs "$GEN_DIR/bench_nested.bfbs" \
    --source "benchmark/fbs/bench_nested.fbs" \
    --generated-header "bench_nested_generated.h" \
    --output "$GEN_DIR/bench_nested_traits.hpp"

CXX_COMMON=(
    g++ -O3 -DNDEBUG -std=c++20 "$CPU_FLAG" -Wall -Wextra
    -I"$REPO_ROOT/include"
    -I"$BENCH_ROOT/src"
    -I"$MSG_GEN_ROOT"
    -I"$GEN_DIR"
    -isystem "$FB_INC_DIR"
)

"${CXX_COMMON[@]}" "$BENCH_ROOT/src/bench_s1_pingpong.cpp" -o "$BUILD_DIR/bench_s1_pingpong" -lzmq -lpthread -lrt
"${CXX_COMMON[@]}" "$BENCH_ROOT/src/bench_s2_paced.cpp" -o "$BUILD_DIR/bench_s2_paced" -lpthread -lrt
"${CXX_COMMON[@]}" "$BENCH_ROOT/src/bench_s3_fanout.cpp" -o "$BUILD_DIR/bench_s3_fanout" -lpthread -lrt
"${CXX_COMMON[@]}" "$BENCH_ROOT/src/bench_s4_serialized.cpp" -o "$BUILD_DIR/bench_s4_serialized" -lpthread -lrt
"${CXX_COMMON[@]}" "$BENCH_ROOT/src/bench_s5_blackboard.cpp" -o "$BUILD_DIR/bench_s5_blackboard" -lpthread -lrt

RUST_NATIVE_FLAGS="-C target-cpu=native${RUSTFLAGS:+ $RUSTFLAGS}"

echo "=== [3/6] Building Eclipse iceoryx2 v0.11.0 peer benchmark (Rust --release, target-cpu=native) ==="
IOX2_STATUS="FAILED"
if (cd "$BENCH_ROOT/iceoryx2_bench" && RUSTFLAGS="$RUST_NATIVE_FLAGS" cargo build --release 2>&1 | tee "$SCRATCH/iceoryx2_build.log"); then
    IOX2_STATUS="BUILT"
fi

echo "=== [4/6] Building HORUS v0.4.1 peer benchmark (Rust --release, target-cpu=native) ==="
HORUS_STATUS="FAILED"
if (cd "$BENCH_ROOT/horus_bench" && RUSTFLAGS="$RUST_NATIVE_FLAGS" cargo build --release 2>&1 | tee "$SCRATCH/horus_build.log"); then
    HORUS_STATUS="BUILT"
fi

echo "=== [5/6] Building ROS 2 Jazzy peer benchmark (colcon C++20 Release) ==="
ROS2_STATUS="FAILED"
if [[ -f /opt/ros/jazzy/setup.bash ]]; then
    set +u
    source /opt/ros/jazzy/setup.bash
    set -u
    if (cd "$ROS2_WS" && colcon build \
        --base-paths "$BENCH_ROOT/ros2_bench/msgs" "$BENCH_ROOT/ros2_bench/app" \
        --build-base "$ROS2_WS/build" \
        --install-base "$ROS2_WS/install" \
        --cmake-args -DCMAKE_BUILD_TYPE=Release 2>&1 | tee "$SCRATCH/ros2_build.log"); then
        ROS2_STATUS="BUILT"
    fi
else
    ROS2_STATUS="SKIPPED (/opt/ros/jazzy/setup.bash not found)"
fi

cat > "$RESULTS_DIR/peer_status.txt" <<EOF
iceoryx2_status=$IOX2_STATUS
horus_status=$HORUS_STATUS
ros2_status=$ROS2_STATUS
EOF
cat "$RESULTS_DIR/peer_status.txt"

if [[ "$IOX2_STATUS" != "BUILT" || "$HORUS_STATUS" != "BUILT" || "$ROS2_STATUS" != "BUILT" ]]; then
    echo "ERROR: One or more peer benchmark suites failed to build." >&2
    exit 1
fi

if [[ "$BUILD_ONLY" == "1" ]]; then
    echo "=== Build-only verification succeeded for all 4 frameworks ==="
    exit 0
fi

echo "=== [6/6] Running multi-framework benchmark suite S1..S5 ==="
RAW_CSV="$RESULTS_DIR/raw_results.csv"
echo "scenario,transport,mode,payload_bytes,subscribers,samples,min_ns,p50_ns,p95_ns,p99_ns,p999_ns,max_ns,mean_ns,throughput_msg_s,dropped,missed,missed_ticks,pub_minflt,pub_majflt,sub_minflt,sub_majflt,pub_nvcsw,pub_nivcsw,sub_nvcsw,sub_nivcsw,agg_pss_kb,agg_rss_kb,backend_note" > "$RAW_CSV"

run_and_capture() {
    local label="$1"
    shift
    echo "--- Running $label ---"
    "$@" | tee /dev/stderr | grep --line-buffered '^CSV,' | sed -u 's/^CSV,//' >> "$RAW_CSV"
}

# 1. miniAWARCH + OS baselines
run_and_capture "S1 Ping-Pong Full RTT (miniAWARCH, raw_shm, AF_UNIX, ZeroMQ)" "$BUILD_DIR/bench_s1_pingpong"
run_and_capture "S2 Paced One-Way (miniAWARCH, AF_UNIX)" "$BUILD_DIR/bench_s2_paced"
run_and_capture "S3 1-to-N Fan-Out (miniAWARCH)" "$BUILD_DIR/bench_s3_fanout"
run_and_capture "S4 SerializedPool FlatBuffers (miniAWARCH)" "$BUILD_DIR/bench_s4_serialized"
run_and_capture "S5 Blackboard (miniAWARCH, pthread_rwlock_shm)" "$BUILD_DIR/bench_s5_blackboard"

# 2. Eclipse iceoryx2 v0.11.0 (S1..S5)
run_and_capture "S1..S5 (Eclipse iceoryx2 v0.11.0)" \
    env ICEORYX2_BENCH_ROOT="$IOX2_ROOT/" "$CARGO_TARGET_DIR/release/iceoryx2_bench" --mode all

# 3. HORUS v0.4.1 (S1..S4)
run_and_capture "S1..S4 (HORUS v0.4.1)" \
    "$CARGO_TARGET_DIR/release/horus_bench" --mode all

# 4. ROS 2 Jazzy (FastDDS default, FastDDS DataSharing LoanedMessage, CycloneDDS default)
set +u
source "$ROS2_WS/install/setup.bash"
set -u
ROS2_BIN="$ROS2_WS/install/ros2_bench_app/lib/ros2_bench_app/ros2_bench"

run_and_capture "S1..S4 (ROS 2 Jazzy rmw_fastrtps_cpp default)" \
    env RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=41 \
    "$ROS2_BIN" --transport ros2_fastrtps --mode all

run_and_capture "S1..S3 (ROS 2 Jazzy rmw_fastrtps_cpp LoanedMessage DataSharing)" \
    env RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=42 \
    ROS_DISABLE_LOANED_MESSAGES=0 \
    RMW_FASTRTPS_USE_QOS_FROM_XML=1 \
    FASTRTPS_DEFAULT_PROFILES_FILE="$BENCH_ROOT/ros2_bench/fastdds_datasharing.xml" \
    "$ROS2_BIN" --transport ros2_fastrtps_loan --loan --mode all

run_and_capture "S1..S4 (ROS 2 Jazzy rmw_cyclonedds_cpp default)" \
    env RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=43 \
    "$ROS2_BIN" --transport ros2_cyclonedds --mode all

python3 "$BENCH_ROOT/generate_report.py" --repo-root "$REPO_ROOT"
echo "=== Multi-framework benchmark suite complete: $RESULTS_DIR/local_report.md ==="
