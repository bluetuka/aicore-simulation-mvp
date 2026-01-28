#!/usr/bin/env bash
source /opt/ros/foxy/setup.bash
source ~/aicore_ws/install/setup.bash

# remove build paths if any hook re-adds them
export PYTHONPATH="$(python3 - <<'PY'
import os
p=[x for x in os.environ.get("PYTHONPATH","").split(":") if x and "/aicore_ws/build/" not in x]
print(":".join(p))
PY
)"
