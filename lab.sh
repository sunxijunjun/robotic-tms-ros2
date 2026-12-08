#!/bin/bash
# Work with the robot PC from the dev PC over SSH (host alias "tmslab" in ~/.ssh/config).
#   ./lab.sh status   commits on the robot PC, whether the stack runs, last failures
#   ./lab.sh deploy   git pull both repos on the robot PC and rebuild (robot stack must be stopped)
#   ./lab.sh pull     copy session/failure logs and calibration results here
# Code goes dev -> GitHub -> robot PC only: never edit code on the robot PC.
set -e
LAB=${TMS_LAB_HOST:-tmslab}
DATA=${TMS_LAB_DATA:-$HOME/tms_lab_data}   # robot-PC data lands here, outside the repos

case "$1" in
  status)
    ssh "$LAB" 'bash -s' <<'EOF'
for r in ~/tms_ws ~/Documents/TMS/local_codes; do
  echo "$r: $(git -C $r log --oneline -1) $(git -C $r status --porcelain --untracked-files=no | grep -q . && echo '(LOCAL CHANGES)')"
done
pgrep -f 'ros2 launch tms_robot_bringup' > /dev/null && echo "robot stack: RUNNING" || echo "robot stack: stopped"
f=$(ls -t ~/tms_session_logs/failures_*.log 2> /dev/null | head -1)
[ -n "$f" ] && { echo "--- last failure log: $f"; tail -15 "$f"; }
EOF
    ;;
  deploy)
    ssh "$LAB" 'bash -s' <<'EOF'
set -e
if pgrep -f 'ros2 launch tms_robot_bringup' > /dev/null; then
  echo "Robot stack is running on the robot PC: close the control panel first. Nothing deployed."; exit 1
fi
git -C ~/tms_ws pull --ff-only
git -C ~/Documents/TMS/local_codes pull --ff-only
source /opt/ros/jazzy/setup.bash
cd ~/tms_ws && colcon build --symlink-install 2>&1 | tail -3
echo "deployed: $(git -C ~/tms_ws log --oneline -1) | camera: $(git -C ~/Documents/TMS/local_codes log --oneline -1)"
EOF
    ;;
  pull)
    mkdir -p "$DATA"
    rsync -a --info=stats1 "$LAB:tms_session_logs/" "$DATA/tms_session_logs/"
    rsync -a --info=stats1 "$LAB:Documents/TMS/local_codes/find_keypoints/calibration/" "$DATA/calibration/"
    echo "Robot PC data in $DATA"
    ;;
  *)
    sed -n '2,6p' "$0"; exit 1 ;;
esac
