#!/usr/bin/env bash
# One command: build, launch, type words on a keyboard that moves for each one, print the score.
#   sim/run.sh             ask for words, one at a time
#   sim/run.sh rover       type this word (or several: sim/run.sh rover mars)
#   sim/run.sh 3 1         type 3 random words; the second number picks which ones
#   TYPING_REPO=<autonomous_typing_zed checkout>, if it is not found by itself
#   SIM_REAL=1  everything that is wrong on a real rover at once: loose and wobbly arm, sun, scattered markers...
#               Any setting below still wins, for example SIM_REAL=1 SIM_SUN=0
#   SIM_VIEW=1  open two windows, the arm and what the software sees; close the arm's to finish
#               It also saves the second one as a video for each word. SIM_RECORD=1 saves it without the window.
#   SIM_CAM_TILT_DEG=1 / SIM_CAM_PAN_DEG=1  tilt the real camera down / turn it left, without telling the software
#   SIM_JOINT_ERR_DEG=0.5  every arm joint is off by 0.5 degrees, in random directions
#   SIM_PLAY_DEG=0.5       every arm joint has 0.5 degrees of free play that the encoders cannot see
#   SIM_BASE_PLAY_DEG=2    the free play of the base joint alone
#   SIM_WOBBLE_DEG=1       the arm stands on a spring: its weight bends it 1 degree and it swings after every move
#   SIM_STICK_DEG=0.1      the motors ignore moves smaller than 0.1 degrees
#   SIM_MARKER_SPREAD_MM=15  markers up to 15 mm from the usual spot, turned, with random numbers
#   SIM_PLACE_CM=15 SIM_PLACE_DEG=10  rover and keyboard badly placed: up to 15 cm off in every direction, and up to
#               10 degrees turned, tilted and rolled. Not part of SIM_REAL
#   SIM_PLACE="x y z yaw tilt roll"  exactly this far off, in cm and degrees: farther, left, up, turned, leaning back, rolled
#               Several separated by ; are used in turn, one for each word
#   SIM_ARM_START_DEG=20  the arm starts each word with every joint up to 20 degrees from the usual start
#   SIM_SUN=1  a low sun from a random side, with the shadows of the arm and a post on the keys, and camera noise
#   SIM_EXPOSURE=3 / SIM_EXPOSURE=0.1  too much or too little light in the camera     SIM_WARM=0.5  sunset colours
#   SIM_KEY_HEIGHT_MM=35  the keys stand 35 mm in front of the panel with the markers
#   SIM_PHOTO=file.png  a straight photo of the real keyboard, cut at its edges, instead of the drawn one
#   SIM_FAULT=stop|manual|crash|camera|jam|finger  break that in the middle of the word and measure what the arm does next
#   SIM_FAULT=hiccup  the camera stops for a moment, and it has to go on typing
#   SIM_CONTACT=dead  the contact sensor never fires     SIM_CONTACT=none  there is no sensor
#   SIM_GPU=cpu  do not use the NVIDIA card     SIM_GPU=/dev/dri/renderD129  use this graphics chip
#   SIM_CAM_DELAY_MS=100  every image arrives this late
#   SIM_KP=4.0 / SIM_KI=0.5  try other loop gains     SIM_COMP=0  no delay compensation     SIM_CAM_HZ=15  camera speed (a ZED 2i at 1080p does 15 or 30)
#   SIM_SERVO=0  turn the camera loop off          SIM_TAG=x  keep results in a separate folder
set -e
if [ -n "$SIM_REAL" ]; then
  export SIM_JOINT_ERR_DEG=${SIM_JOINT_ERR_DEG:-0.5} SIM_PLAY_DEG=${SIM_PLAY_DEG:-0.5} SIM_BASE_PLAY_DEG=${SIM_BASE_PLAY_DEG:-2}
  export SIM_WOBBLE_DEG=${SIM_WOBBLE_DEG:-1} SIM_STICK_DEG=${SIM_STICK_DEG:-0.1} SIM_CAM_TILT_DEG=${SIM_CAM_TILT_DEG:-1}
  export SIM_MARKER_SPREAD_MM=${SIM_MARKER_SPREAD_MM:-20} SIM_KEY_HEIGHT_MM=${SIM_KEY_HEIGHT_MM:-35} SIM_SUN=${SIM_SUN:-1}
  PICTURE=$HOME/.cache/typing_sim/redragon.png
  [ -z "$SIM_PHOTO" ] && [ -e "$PICTURE" ] && SIM_PHOTO=$PICTURE
fi
HERE=$(cd "$(dirname "$0")/.." && pwd); SEED=${SIM_SEED:-1}; N=3; WORDS=; ASK=
case "$1" in
  '') [ -t 0 ] && ASK=1 ;;
  *[!0-9]*) WORDS=$(printf '%s\n' "$@") ;;
  *) N=$1; SEED=${2:-$SEED} ;;
esac
NEXT_TO=$HERE/../../autonomous_typing_zed.worktrees/$(basename "$HERE")
[ -z "$TYPING_REPO" ] && [ -d "$NEXT_TO/src" ] && TYPING_REPO=$(cd "$NEXT_TO" && pwd)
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
PHOTO=()
[ -z "$SIM_PHOTO" ] || PHOTO=(-v "$(realpath -e "$SIM_PHOTO")":/photo.png:ro)
VIEW=
if [ -n "$SIM_VIEW" ]; then
  VIEW="-e SIM_VIEW=1 -e DISPLAY=$DISPLAY -e QT_X11_NO_MITSHM=1 -v /tmp/.X11-unix:/tmp/.X11-unix"
  [ "$DRAW" = "NVIDIA card" ] && VIEW="$VIEW -e __NV_PRIME_RENDER_OFFLOAD=1 -e __GLX_VENDOR_LIBRARY_NAME=nvidia"
fi
docker run --rm ${ASK:+-it -e SIM_ASK=1} -e SIM_WORDS="$WORDS" --network none --cpus "${SIM_CPUS:-8}" --shm-size 3g -e FASTRTPS_DEFAULT_PROFILES_FILE=/src/mi_rover_description/sim/dds.xml -u "$(id -u):$(id -g)" -e HOME=/tmp \
  -e SIM_OUT=/cache/$OUT -e SIM_CAM_TILT_DEG -e SIM_CAM_PAN_DEG -e SIM_JOINT_ERR_DEG -e SIM_PLAY_DEG -e SIM_BASE_PLAY_DEG -e SIM_WOBBLE_DEG -e SIM_STICK_DEG -e SIM_SUN -e SIM_FAULT -e SIM_EXPOSURE -e SIM_WARM -e SIM_KP -e SIM_KI -e SIM_COMP -e SIM_CAM_HZ -e SIM_CAM_DELAY_MS -e SIM_CONTACT -e SIM_PLACE -e SIM_PLACE_CM -e SIM_PLACE_DEG -e SIM_ARM_START_DEG -e SIM_MARKER_SPREAD_MM -e SIM_RECORD -e SIM_KEY_HEIGHT_MM -e SIM_SEED=$SEED -e SIM_SERVO=${SIM_SERVO:-1} $GPU $VIEW "${PHOTO[@]}" -e ROS_LOCALHOST_ONLY=1 -e IGN_IP=127.0.0.1 -e IGN_PARTITION=typing \
  -v "$HERE":/src/mi_rover_description:ro -v "$TYPING_REPO/src":/src/typing:ro -v "$CACHE":/cache \
  "${SIM_IMAGE:-ros2_humble_gazebo:latest}" bash -c '
    source /opt/ros/humble/setup.bash; cd /cache
    flock build.lock colcon build --symlink-install --base-paths /src --packages-select typing_interfaces arm_ik zed_aruco mi_rover_description \
      > $SIM_OUT/build.log 2>&1 || { tail -30 $SIM_OUT/build.log; exit 1; }
    source install/setup.bash
    python3 /src/mi_rover_description/sim/keyboard.py $SIM_OUT
    ros2 launch /src/mi_rover_description/sim/typing_sim.launch.py > $SIM_OUT/sim.log 2>&1 &
    if [ -n "$SIM_VIEW" ]; then
      IGN_GAZEBO_RESOURCE_PATH=/cache/install/mi_rover_description/share \
        ign gazebo -g --gui-config /src/mi_rover_description/sim/view.config > $SIM_OUT/view.log 2>&1 &
      WINDOW=$!
    fi
    python3 /src/mi_rover_description/sim/judge.py '"$N $SEED"'
    if [ -n "$SIM_VIEW" ]; then echo "Close the Gazebo window to finish."; wait $WINDOW; fi'
