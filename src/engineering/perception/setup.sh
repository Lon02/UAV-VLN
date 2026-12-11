#!/usr/bin/env bash
# Install/export only. Does not start ROS, a camera or any flight process.
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/env.sh"
P="$PERCEPTION_ROOT"
[[ -x "$P/.venv/bin/python" ]] || python3 -m venv --system-site-packages "$P/.venv"
[[ -x "$P/.venv-export/bin/python" ]] || python3 -m venv "$P/.venv-export"
"$P/.venv/bin/python" -m pip install -r "$P/requirements-runtime.txt"
"$P/.venv-export/bin/python" -m pip install 'torch==2.6.0+cpu' 'torchvision==0.21.0+cpu' \
  --index-url https://download.pytorch.org/whl/cpu
"$P/.venv-export/bin/python" -m pip install -r "$P/requirements-export.txt"
# A pinned tokenizer dependency, used only when exporting text prompts.
"$P/.venv-export/bin/python" -m pip install \
  'clip @ git+https://github.com/ultralytics/CLIP.git@7ffa84b3bfa40c42ecc1c77147a855e69cb2dd40'
cd "$P/models"
"$P/.venv-export/bin/python" "$P/export_model.py"
