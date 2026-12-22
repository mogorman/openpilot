#!/usr/bin/env bash

# Apply jvePilot patches before starting. Do not require +x; a git checkout
# often leaves the script mode as 644 and the old -x test skipped it.
if [ -f jvePilot/apply_patches.sh ]; then
  bash jvePilot/apply_patches.sh
fi

exec ./launch_chffrplus.sh
