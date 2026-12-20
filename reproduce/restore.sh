#!/usr/bin/env bash
# Run in the transfer folder next to the archives. Never overwrite an experiment.
set -eo pipefail
cd "$(dirname "$0")"
if [[ -e SYX || -L SYX ]]; then echo '当前目录已有 SYX，请移至新的空目录再恢复。' >&2; exit 1; fi
sha256sum -c SHA256SUMS
tar -xzf SYX-code-results.tar.gz
cat SYX-media.tar.part-* | tar -xf -
mkdir SYX/.ptv3
tar -xzf PTV3-linux-x86_64.tar.gz -C SYX/.ptv3
SYX/.ptv3/bin/python SYX/.ptv3/bin/conda-unpack
cd SYX
bash reproduce/build.sh
bash reproduce/check.sh --require-bags
