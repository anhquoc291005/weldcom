#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
exec bash run.sh --view "$@"
