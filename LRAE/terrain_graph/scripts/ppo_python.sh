#!/usr/bin/env bash
# Policy only: keep the ROS system Python separate.
set -e
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd -P)
export PYTHONNOUSERSITE=1
unset CONDA_PREFIX
if [[ -n "${SYX_PPO_PYTHON:-}" ]]; then
    exec "$SYX_PPO_PYTHON" "$@"
fi
for py in "$root/.ptv3/bin/python" "$HOME/anaconda3/envs/PTV3/bin/python" "$HOME/miniconda3/envs/PTV3/bin/python"; do
    if [[ -x "$py" ]]; then exec "$py" "$@"; fi
done
echo '请先准备 PTV3 环境或设置 SYX_PPO_PYTHON 为 Python 解释器的绝对路径。' >&2
exit 2
