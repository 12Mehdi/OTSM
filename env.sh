# Environment for OTSM. Source it (don't run it), in every new terminal:
#
#     source <path to the repository>/env.sh
#
# It finds the repository by itself, so it works wherever the repository is cloned.
# It sets up ROS 2, the workspace (if built), the Python venv (if there) and the
# variables the Python code uses: PYTHONPATH, URDF, LIMITS. It warns if python3
# is not the version in .python-version (the version the code was tested with).
#
# Optional, set before sourcing:
#   ROS_DISTRO   ROS 2 distribution (default: jazzy)
#   OTSM_VENV    Python venv folder (default: ~/OTSM_venv)

OTSM_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export OTSM_DIR

_ros_setup="/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
if [ -f "$_ros_setup" ]; then
    source "$_ros_setup"
else
    echo "env.sh: $_ros_setup not found - is ROS 2 installed? (set ROS_DISTRO)" >&2
fi
unset _ros_setup
[ -f "$OTSM_DIR/install/setup.bash" ] && source "$OTSM_DIR/install/setup.bash"

_venv="${OTSM_VENV:-$HOME/OTSM_venv}"
[ -f "$_venv/bin/activate" ] && source "$_venv/bin/activate"
unset _venv

# Warn (don't stop) if python3 is not the tested version.
_want="$(cat "$OTSM_DIR/.python-version" 2>/dev/null)"
_have="$(python3 -c 'import sys; print("%d.%d" % sys.version_info[:2])' 2>/dev/null)"
if [ -n "$_want" ] && [ "$_have" != "$_want" ]; then
    echo "env.sh: python3 is ${_have:-missing}, but the code was tested with $_want" >&2
fi
unset _want _have

case ":$PYTHONPATH:" in
    *":$OTSM_DIR/src:"*) ;;  # already there (sourced twice)
    *) export PYTHONPATH="$OTSM_DIR/src${PYTHONPATH:+:$PYTHONPATH}" ;;
esac
export URDF="$OTSM_DIR/src/ros/fr5_full.urdf"
export LIMITS="$OTSM_DIR/src/ros/fairino5_v6_moveit2_config/config/joint_limits.yaml"
