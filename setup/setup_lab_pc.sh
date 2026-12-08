#!/bin/bash
# One-time native setup of the robot PC (Ubuntu 24.04). Replaces the Docker
# image: code is updated with `git pull` + colcon build, no image rebuild.
#
#   git clone https://github.com/sunxijunjun/robotic-tms-ros2.git ~/tms_ws
#   bash ~/tms_ws/setup/setup_lab_pc.sh        # asks for the sudo password
#
# Same software as the Docker image that ran on the robot (2026-09-18):
# ROS packages from the dated snapshot, Python packages pinned to the image's
# versions. Safe to run again: finished steps are skipped.
set -e
if [ "$(id -u)" = 0 ]; then echo "Run as your user, not with sudo."; exit 1; fi
SETUP=$(cd "$(dirname "$0")" && pwd)
WS=$(cd "$SETUP/.." && pwd)
VISION_REPO=git@github-robotms-vision:sunxijunjun/ROBOTMS_Vision.git   # private: deploy key below
VISION_BRANCH=Integration
VISION_DIR=$HOME/Documents/TMS/local_codes
ROS_SNAPSHOT=2026-06-18   # the newer rviz in the moving repo broke the 3D view
say() { echo; echo "=== $1"; }

say "1/8 ROS 2 Jazzy from snapshot $ROS_SNAPSHOT (all packages of the old robot PC)"
sudo cp "$SETUP/ros-snapshots-keyring.gpg" /usr/share/keyrings/ros-snapshots-keyring.gpg
echo "deb [signed-by=/usr/share/keyrings/ros-snapshots-keyring.gpg] http://snapshots.ros.org/jazzy/$ROS_SNAPSHOT/ubuntu noble main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt-get update
sudo apt-get install -y ros-jazzy-desktop python3-colcon-common-extensions python3-rosdep \
  python3-pip git setserial rsync
# names that no longer exist in the snapshot are skipped, as in the Docker build
sudo apt-get install -y $(grep -Fxf <(apt-cache pkgnames ros-jazzy) "$SETUP/ros_jazzy_packages.txt")

say "2/8 Python packages for the camera pipeline (versions of the Docker image)"
# numpy/scipy stay at the Ubuntu versions ROS is built against.
echo -e "numpy==1.26.4\nscipy==1.11.4" > /tmp/tms_pip_constraints.txt
sudo pip3 install --break-system-packages -c /tmp/tms_pip_constraints.txt \
  torch==2.14.0+cpu torchvision==0.29.0+cpu --index-url https://download.pytorch.org/whl/cpu
sudo pip3 install --break-system-packages -c /tmp/tms_pip_constraints.txt \
  opencv-contrib-python==4.11.0.86 pyrealsense2==2.58.4.10922 pyserial==3.5

say "3/8 Serial devices (/dev/fts, /dev/uc4), real-time priority for the UR driver"
sudo cp "$SETUP/99-usb-serial.rules" /etc/udev/rules.d/
sudo udevadm control --reload && sudo udevadm trigger
getent group realtime > /dev/null || sudo groupadd realtime
sudo usermod -aG dialout,plugdev,realtime "$USER"
# the Docker container ran with --ulimit rtprio=99 --ulimit memlock=-1
printf '@realtime - rtprio 99\n@realtime - memlock unlimited\n' | sudo tee /etc/security/limits.d/90-tms-realtime.conf > /dev/null

say "4/8 Wired network to the robot: PC 192.168.0.1, robot 192.168.0.2"
if nmcli -t -f NAME con show | grep -qx ur10e; then
  echo "connection 'ur10e' already exists, skipping"
else
  ETH=$(nmcli -t -f DEVICE,TYPE dev | awk -F: '$2=="ethernet"{print $1}')
  if [ "$(echo "$ETH" | grep -c .)" = "1" ]; then
    sudo nmcli con add type ethernet ifname "$ETH" con-name ur10e ipv4.method manual ipv4.addresses 192.168.0.1/24
    sudo nmcli con up ur10e || echo "(cable not plugged in yet: the connection comes up when it is)"
  else
    echo "!! Could not pick the ethernet port (found: $(echo $ETH | tr '\n' ' ')). Run by hand:"
    echo "   sudo nmcli con add type ethernet ifname <port> con-name ur10e ipv4.method manual ipv4.addresses 192.168.0.1/24"
  fi
fi
if sudo ufw status 2>/dev/null | grep -q "Status: active"; then
  sudo ufw allow from 192.168.0.2 to any proto tcp port 50001:50004
  sudo ufw allow from 192.168.0.0/24
fi

say "5/8 Camera pipeline repository (private, read-only deploy key)"
KEY=$HOME/.ssh/robotms_vision_deploy
mkdir -p ~/.ssh && chmod 700 ~/.ssh
[ -f "$KEY" ] || ssh-keygen -t ed25519 -N '' -C "robot-pc read-only $(hostname)" -f "$KEY"
grep -q '^Host github-robotms-vision$' ~/.ssh/config 2>/dev/null || cat >> ~/.ssh/config <<EOF

Host github-robotms-vision
    HostName github.com
    User git
    IdentityFile $KEY
    IdentitiesOnly yes
EOF
chmod 600 ~/.ssh/config
ssh-keygen -F github.com > /dev/null 2>&1 || ssh-keyscan -t ed25519 github.com >> ~/.ssh/known_hosts 2> /dev/null
if [ ! -d "$VISION_DIR/.git" ]; then
  mkdir -p "$(dirname "$VISION_DIR")"
  if ! git clone -b "$VISION_BRANCH" "$VISION_REPO" "$VISION_DIR"; then
    echo
    echo "!! Add this key on GitHub: ROBOTMS_Vision > Settings > Deploy keys > Add deploy key"
    echo "!! (leave 'Allow write access' unchecked), then run this script again:"
    echo; cat "$KEY.pub"; echo
    exit 1
  fi
fi

say "6/8 ROS dependencies of the workspace"
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init
rosdep update
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths "$WS/src" --ignore-src -r -y

say "7/8 Build the workspace"
cd "$WS" && colcon build --symlink-install

say "8/8 Shell setup and desktop icon"
grep -q 'tms_ws/install/local_setup.bash' ~/.bashrc || cat >> ~/.bashrc <<'EOF'
source /opt/ros/jazzy/setup.bash
source ~/tms_ws/install/local_setup.bash
EOF
mkdir -p ~/Desktop ~/tms_session_logs
DESK=~/Desktop/tms_robot.desktop
SHARE=$WS/install/tms_robot_bringup/share/tms_robot_bringup/desktop
cat > "$DESK" <<EOF
[Desktop Entry]
Version=1.0
Type=Application
Name=TMS Robot
Comment=Robot stack, control panel and camera pipeline
Exec=$SHARE/run_all_launch_with_camera.sh
Icon=$SHARE/robotic_tms_group.jpg
Terminal=false
Categories=Development;
EOF
chmod +x "$DESK"
gio set "$DESK" metadata::trusted true 2> /dev/null || true

echo
echo "=== Setup finished. LOG OUT AND LOG IN AGAIN (dialout and realtime groups)."
echo "=== Start the robot with the 'TMS Robot' desktop icon."
