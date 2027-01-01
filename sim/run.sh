#!/usr/bin/env bash
# One command: build, launch, type random words on a moving keyboard, print the score.
#   sim/run.sh [trials] [seed]        TYPING_REPO=<autonomous_typing_zed checkout>
#   SIM_CAM_TILT_DEG=1 / SIM_CAM_PAN_DEG=1  tilt the real camera down / turn it left, without telling the software
#   SIM_JOINT_ERR_DEG=0.5  every arm joint is off by 0.5 degrees, in random directions
#   SIM_PLAY_DEG=0.5       every arm joint has 0.5 degrees of free play that the encoders cannot see
#   SIM_CONTACT=dead  the contact sensor never fires     SIM_CONTACT=none  there is no sensor
#   SIM_GPU=cpu  do not use the NVIDIA card     SIM_GPU=/dev/dri/renderD129  use this graphics chip
#   SIM_CAM_DELAY_MS=100  every image arrives this late
#   SIM_KP=1.0 / SIM_KI=0  try other loop gains     SIM_COMP=0  no delay compensation     SIM_CAM_HZ=15  camera speed (a ZED 2i at 1080p does 15 or 30)
#   SIM_SERVO=0  turn the camera loop off          SIM_TAG=x  keep results in a separate folder
set -e
HERE=$(cd "$(dirname "$0")/.." && pwd); N=${1:-3}; SEED=${2:-1}
: "${TYPING_REPO:?set TYPING_REPO to the autonomous_typing_zed checkout}"
CACHE=${SIM_CACHE:-$HOME/.cache/typing_sim}; OUT=out_${SIM_TAG:+${SIM_TAG}_}$SEED; mkdir -p "$CACHE/$OUT"
# Who draws the camera images: the NVIDIA card if there is one, else the processor.
LIB=/usr/lib/x86_64-linux-gnu; EGL=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
NV=$(nvidia-smi --query-gpu=driver_version --format=csv,noheader 2>/dev/null | head -1) || NV=
if [ -z "$SIM_GPU" ] && [ -n "$NV" ] && [ -e "$LIB/libEGL_nvidia.so.$NV" ] && [ -e $EGL ]; then
  # Lend the container the card and the driver files, so the NVIDIA container toolkit is not needed.
  GPU="-e __EGL_VENDOR_LIBRARY_FILENAMES=$EGL -v $EGL:$EGL:ro"
  for d in /dev/nvidia0 /dev/nvidiactl /dev/nvidia-modeset /dev/nvidia-uvm; do [ -e $d ] && GPU="$GPU --device $d"; done
  for f in "$LIB"/*nvidia*.so."$NV"; do
    GPU="$GPU -v $f:$f:ro"
    for n in "${f%."$NV"}".0 "${f%."$NV"}".1; do [ -e "$n" ] && GPU="$GPU -v $f:$n:ro"; done
  done
  DRAW="NVIDIA card"
elif [ -n "$SIM_GPU" ] && [ "$SIM_GPU" != cpu ]; then
  GPU="--device $SIM_GPU --group-add $(stat -c %g "$SIM_GPU")"; DRAW=$SIM_GPU
else
  GPU="-e LIBGL_ALWAYS_SOFTWARE=1"; DRAW=processor
fi
echo "camera drawn by: $DRAW"
docker run --rm --network none --cpus "${SIM_CPUS:-8}" -u "$(id -u):$(id -g)" -e HOME=/tmp \
  -e SIM_OUT=/cache/$OUT -e SIM_CAM_TILT_DEG -e SIM_CAM_PAN_DEG -e SIM_JOINT_ERR_DEG -e SIM_PLAY_DEG -e SIM_KP -e SIM_KI -e SIM_COMP -e SIM_CAM_HZ -e SIM_CAM_DELAY_MS -e SIM_CONTACT -e SIM_SEED=$SEED -e SIM_SERVO=${SIM_SERVO:-1} $GPU -e ROS_LOCALHOST_ONLY=1 -e IGN_IP=127.0.0.1 -e IGN_PARTITION=typing \
  -v "$HERE":/src/mi_rover_description:ro -v "$TYPING_REPO/src":/src/typing:ro -v "$CACHE":/cache \
  "${SIM_IMAGE:-ros2_humble_gazebo:latest}" bash -c '
    source /opt/ros/humble/setup.bash; cd /cache
    flock build.lock colcon build --symlink-install --base-paths /src --packages-select typing_interfaces arm_ik zed_aruco mi_rover_description \
      > $SIM_OUT/build.log 2>&1 || { tail -30 $SIM_OUT/build.log; exit 1; }
    source install/setup.bash
    python3 /src/mi_rover_description/sim/keyboard.py $SIM_OUT
    ros2 launch /src/mi_rover_description/sim/typing_sim.launch.py > $SIM_OUT/sim.log 2>&1 &
    python3 /src/mi_rover_description/sim/judge.py '"$N $SEED"
