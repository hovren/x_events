#!/bin/bash
# Runs x_evaluate's `evaluate` binary (HASTE frontend) on one sequence.
# Usage: run_sequence.sh SEQUENCE OUT_DIR [OVERRIDE.yaml | key=value ...]
# Expects to run inside the build container (see README.md); paths via env:
#   XVIO_DATASET_DIR (default /home/user/jpl-x/data), WS (catkin workspace, default /home/user/jpl-x/ws)
set -e
SEQ=$1; OUT=$2; shift 2
D=${XVIO_DATASET_DIR:-/home/user/jpl-x/data}
WS=${WS:-/home/user/jpl-x/ws}
HERE=$(cd "$(dirname "$0")" && pwd)
XE=$WS/src/x_evaluate
EXTRA=()
case $SEQ in
  shapes_6dof)
    # from x_evaluate/test/evaluate.yaml ("Shapes 6DOF")
    BAG=$D/rpg_davis_data/shapes_6dof.bag; BASE=$XE/params_rpg_davis.yaml
    TOPICS="--events_topic /dvs/events --image_topic /dvs/image_raw --pose_topic /optitrack/davis --imu_topic /dvs/imu"
    INIT=("p=[4.346317210366623, 1.7357815456832344, 1.358592863606204]"
          "v=[0.004762307341565391, 0.01271341553971565, -0.013871390353688104]"
          "q=[-0.4831137434015021, 0.5017276809406012, -0.5046097649986157, 0.5101366779428779]");;
  boxes_6dof)
    BAG=$D/rpg_davis_data/boxes_6dof.bag; BASE=$XE/params_rpg_davis.yaml
    TOPICS="--events_topic /dvs/events --image_topic /dvs/image_raw --pose_topic /optitrack/davis --imu_topic /dvs/imu"
    INIT=("p=[0.3973783621825099, 1.4634966189993928, 1.277009988555527]"
          "v=[0.005244464576511771, 0.004622359700309431, -0.007213097233903303]"
          "q=[0.0073897794554689862, -0.06762916364373475, 0.8856791184114311, -0.4592866061561111]");;
  outdoor_forward_1)
    # UZH-FPV outdoor forward 1; calibration and initial state in fpv_outdoor_forward_overrides.yaml.
    # Starts at the first ground-truth sample (28.4 s into the bag).
    BAG=$D/fpv/outdoor_forward_1_davis_with_gt.bag; BASE=$XE/params_rpg_fpv.yaml
    TOPICS="--events_topic /dvs/events --image_topic /dvs/image_raw --pose_topic /groundtruth/pose --imu_topic /dvs/imu"
    INIT=("$HERE/fpv_outdoor_forward_overrides.yaml"); EXTRA=(--from 1540113194.6);;
  outdoor_forward_1_moving)
    # same, but starting at motion onset (1.6 s after the first ground-truth sample); state from /groundtruth/pose
    # at t = 1540113196.202 (p: mean over 100 ms, v: displacement over 100 ms, q: first sample)
    BAG=$D/fpv/outdoor_forward_1_davis_with_gt.bag; BASE=$XE/params_rpg_fpv.yaml
    TOPICS="--events_topic /dvs/events --image_topic /dvs/image_raw --pose_topic /groundtruth/pose --imu_topic /dvs/imu"
    INIT=("$HERE/fpv_outdoor_forward_overrides.yaml"
          "p=[-1.1458609091610787, -6.021258848046083, -0.21915019784634587]"
          "v=[0.11850758436309011, -0.27602237022578985, -0.011776612939502447]"
          "q=[-0.333474048586194, 0.236466323929374, 0.674585095480982, -0.614665507021319]")
    EXTRA=(--from 1540113196.2);;
  *) echo "unknown sequence $SEQ"; exit 1;;
esac
mkdir -p "$OUT"
python3 "$HERE/make_params.py" "$BASE" "$OUT/params_in.yaml" "${INIT[@]}" "$@"
source $WS/devel/setup.bash
START=$(date +%s); $WS/devel/lib/x_evaluate/evaluate --frontend ${FRONTEND:-HASTE} --input_bag "$BAG" --params_file "$OUT/params_in.yaml" \
  --output_folder "$OUT" $TOPICS "${EXTRA[@]}" > "$OUT/stdout.log" 2> "$OUT/stderr.log" || echo "evaluate exit code $?"
echo "wall time: $(( $(date +%s) - START )) s"
grep -E "\[HASTE\]" "$OUT/stdout.log" "$OUT/stderr.log" || true
