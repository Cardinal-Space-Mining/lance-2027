# Run by pixi when it enters the environment.
# Only what is in this repository counts. CMake and the loader would otherwise prefer
# what the terminal came with: a sourced /opt/ros, an active venv, another worktree.
export VIRTUAL_ENV=
for name in AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH LD_LIBRARY_PATH PKG_CONFIG_PATH PYTHONPATH; do
    eval "entries=\${$name:-}"
    ours=$(printf '%s' "$entries" | tr ':' '\n' | grep -F -e "$PIXI_PROJECT_ROOT/" -e "$CONDA_PREFIX" | paste -sd: -)
    if [ -n "$entries" ]; then export "$name=$ours"; fi
done
unset name entries ours

# What was built becomes visible:
if [ -f "$PIXI_PROJECT_ROOT/install/local_setup.sh" ]; then
    . "$PIXI_PROJECT_ROOT/install/local_setup.sh"
fi
export PYTHONPATH="$PIXI_PROJECT_ROOT:$PIXI_PROJECT_ROOT/sim${PYTHONPATH:+:$PYTHONPATH}"
# ROS stays on this computer (config/cyclonedds.xml says why):
export CYCLONEDDS_URI="file://$PIXI_PROJECT_ROOT/config/cyclonedds.xml"
# Worktrees share what was compiled: to ccache, paths inside each of them are the same.
export CCACHE_BASEDIR="$PIXI_PROJECT_ROOT" CCACHE_NOHASHDIR=1
