#!/bin/bash
# Optional laptop shortcut for the camera calibration. The calibration itself is installed on the robot
# with lwm_tf and runs there on its own:
#
#   ssh booster@<robot>   then   ros2 run lwm_tf camera_calibration [field|check|ground|selftest] [options]
#
# This script does the same over SSH and, for `check`, copies the detection image back.
set -e

ROBOT_USER="booster"
ROBOT_PATH="/home/booster/humanoid"   # deploy.sh default

usage() {
    echo "Usage: $0 <robot-host> [field|check|ground|selftest] [options passed to the robot command]"
    echo ""
    echo "  -U, --user USER     SSH user (default: $ROBOT_USER)"
    echo "  -p, --path PATH     Deployed workspace on the robot (default: $ROBOT_PATH)"
    echo ""
    echo "Examples:"
    echo "  $0 10.0.0.24 check"
    echo "  $0 10.0.0.24 field --no-save"
    echo "  $0 10.0.0.24 field --field-name Incheon2026"
    echo "Robot-side options: $0 <robot-host> field --help"
}

ROBOT_HOST=""
ARGS=()
while [[ $# -gt 0 ]]; do
    case $1 in
        -U|--user) ROBOT_USER="$2"; shift 2 ;;
        -p|--path) ROBOT_PATH="$2"; shift 2 ;;
        -h) usage; exit 0 ;;
        *)
            if [ -z "$ROBOT_HOST" ]; then ROBOT_HOST="$1"; else ARGS+=("$1"); fi
            shift
            ;;
    esac
done
if [ -z "$ROBOT_HOST" ]; then
    usage
    exit 1
fi

TARGET="$ROBOT_USER@$ROBOT_HOST"
CMD="$ROBOT_PATH/lwm_tf/lib/lwm_tf/camera_calibration"
# shellcheck disable=SC2029  # arguments are quoted locally for the remote shell on purpose
ssh -t "$TARGET" "test -x $CMD || { echo 'camera_calibration is not deployed on the robot: run scripts/deploy.sh first'; exit 1; }; $CMD$(printf ' %q' "${ARGS[@]}")"

if [ "${ARGS[0]:-}" = "check" ]; then
    scp -q "$TARGET:camera_field_calibration/check_lines.png" "./check_lines_${ROBOT_HOST}.png" \
        && echo "copied to ./check_lines_${ROBOT_HOST}.png"
fi
