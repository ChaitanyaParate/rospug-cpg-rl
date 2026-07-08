#!/bin/bash
# docker-entrypoint-train.sh
# Training container entrypoint — no ROS, no catkin workspace.
set -e

# Verify GPU is visible (non-fatal — log only)
if python3 -c "import torch; assert torch.cuda.is_available()" 2>/dev/null; then
    GPU=$(python3 -c "import torch; print(torch.cuda.get_device_name(0))")
    echo "[train] GPU: ${GPU}"
else
    echo "[train] WARNING: CUDA not available — training will run on CPU."
fi

exec "$@"
