#!/usr/bin/env bash
# Builds the moveit_core fuzz targets and the functional oracle.
#
# The ROS 2 Rolling binary packages in the image (ros-rolling-moveit-core and its dependencies,
# installed by mayhem/Dockerfile at the same version as this tree) provide every library this tree
# links against. The moveit_core sources the targets fuzz are compiled HERE, from this checkout, with
# $SANITIZER_FLAGS, and linked into each binary; their definitions interpose the binary copies in
# /opt/ros/rolling/lib, so the fuzzed code is the instrumented code from this tree.
set -euo pipefail

[ -n "${SOURCE_DATE_EPOCH:-}" ] || unset SOURCE_DATE_EPOCH

: "${SANITIZER_FLAGS=-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer}"
: "${DEBUG_FLAGS:=-g -gdwarf-3}"
: "${CC:=clang}" ; : "${CXX:=clang++}" ; : "${LIB_FUZZING_ENGINE:=-fsanitize=fuzzer}"
: "${MAYHEM_JOBS:=$(nproc)}"
: "${COVERAGE_FLAGS=}"
: "${ROS_PREFIX:=/opt/ros/rolling}"
: "${STANDALONE_FUZZ_MAIN:=/opt/mayhem/StandaloneFuzzTargetMain.c}"
export SANITIZER_FLAGS DEBUG_FLAGS CC CXX LIB_FUZZING_ENGINE MAYHEM_JOBS COVERAGE_FLAGS

cd "$SRC"
OUT=mayhem/build-fuzz     # gitignored (mayhem/.gitignore)
mkdir -p "$OUT/san" "$OUT/plain"

# Upstream sources under test (the code the targets reach).
SOURCES=(
  moveit_core/planning_scene/src/planning_scene.cpp
  moveit_core/robot_state/src/conversions.cpp
  moveit_core/collision_detection/src/world.cpp
  moveit_core/collision_detection/src/world_diff.cpp
  moveit_core/distance_field/src/distance_field.cpp
  moveit_core/distance_field/src/propagation_distance_field.cpp
  moveit_core/robot_model/src/aabb.cpp
  moveit_core/robot_model/src/fixed_joint_model.cpp
  moveit_core/robot_model/src/floating_joint_model.cpp
  moveit_core/robot_model/src/joint_model.cpp
  moveit_core/robot_model/src/joint_model_group.cpp
  moveit_core/robot_model/src/link_model.cpp
  moveit_core/robot_model/src/planar_joint_model.cpp
  moveit_core/robot_model/src/prismatic_joint_model.cpp
  moveit_core/robot_model/src/revolute_joint_model.cpp
  moveit_core/robot_model/src/robot_model.cpp
)

# This tree's headers first, then the ROS install (each package has its own include/<pkg> root).
INCS=()
for d in moveit_core/*/include; do INCS+=("-I$d"); done
INCS+=("-I$ROS_PREFIX/include")
for d in "$ROS_PREFIX"/include/*/; do INCS+=("-I${d%/}"); done
INCS+=(-I/usr/include/eigen3 -Imayhem/harnesses)

# Every moveit_core library the binary packages ship plus the ROS/third-party libraries the
# compiled sources call directly.
LIBS=(-L"$ROS_PREFIX/lib" -L"$ROS_PREFIX/lib/x86_64-linux-gnu" -Wl,-rpath,"$ROS_PREFIX/lib"
      -Wl,-rpath,"$ROS_PREFIX/lib/x86_64-linux-gnu" -Wl,--no-as-needed -Wl,--copy-dt-needed-entries)
for l in "$ROS_PREFIX"/lib/libmoveit_*.so; do
  n=$(basename "$l" .so); n=${n#lib}
  case "$n" in *rosidl_generator_py*|moveit_test_utils) continue ;; esac
  LIBS+=("-l$n")
done
LIBS+=(-lrclcpp -lrandom_numbers -lrcutils -lrcl -lrmw -lgeometric_shapes -lsrdfdom -lurdfdom_model -lurdf
       -loctomap -loctomath -lfcl -ltf2 -lconsole_bridge -lboost_iostreams -lz -lpthread -lm)

STD=(-std=c++17 -fPIC)

# compile <variant-dir> <flags...> : compile SOURCES into $OUT/<variant>/, a few at a time.
compile() {
  local dir=$1; shift
  local src pids=() n=0
  for src in "${SOURCES[@]}"; do
    "$CXX" "${STD[@]}" "$@" "${INCS[@]}" -c "$src" -o "$dir/$(echo "$src" | tr / _).o" &
    pids+=($!)
    if (( ++n % MAYHEM_JOBS == 0 )); then for p in "${pids[@]}"; do wait "$p"; done; pids=(); fi
  done
  for p in "${pids[@]}"; do wait "$p"; done
}

# (a) sanitized + coverage-instrumented upstream objects and harnesses (DWARF 3)
COV_FLAGS=-fsanitize=fuzzer-no-link
compile "$OUT/san" $SANITIZER_FLAGS $COV_FLAGS $DEBUG_FLAGS -O1
$CXX $SANITIZER_FLAGS $DEBUG_FLAGS -c mayhem/lsan_off.cc -o "$OUT/lsan_off.o"
$CC $SANITIZER_FLAGS $DEBUG_FLAGS -c "$STANDALONE_FUZZ_MAIN" -o "$OUT/standalone_main.o"

TARGETS=(fuzz_scene_geometry fuzz_distance_field fuzz_robot_model fuzz_planning_scene_msg)
for t in "${TARGETS[@]}"; do
  $CXX "${STD[@]}" $SANITIZER_FLAGS $COV_FLAGS $DEBUG_FLAGS -O1 "${INCS[@]}" -c "mayhem/harnesses/$t.cpp" -o "$OUT/$t.o"
  $CXX $SANITIZER_FLAGS $DEBUG_FLAGS $LIB_FUZZING_ENGINE "$OUT/$t.o" "$OUT"/san/*.o "$OUT/lsan_off.o" \
    "${LIBS[@]}" -o "/mayhem/$t"
  $CXX $SANITIZER_FLAGS $COV_FLAGS $DEBUG_FLAGS "$OUT/$t.o" "$OUT/standalone_main.o" "$OUT"/san/*.o "$OUT/lsan_off.o" \
    "${LIBS[@]}" -o "/mayhem/$t-standalone"
done

# (b) the functional oracle, with normal flags (no sanitizers), from the same sources
compile "$OUT/plain" -O1 -g $COVERAGE_FLAGS
$CXX "${STD[@]}" -O1 -g $COVERAGE_FLAGS "${INCS[@]}" mayhem/harnesses/oracle.cpp "$OUT"/plain/*.o \
  "${LIBS[@]}" -o "$OUT/oracle"

echo "built: ${TARGETS[*]} (+ -standalone) and $OUT/oracle"
