#!/usr/bin/env bash
set -euo pipefail
package_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
python_bin="$package_dir/../../.venv/bin/python"
if [[ ! -x "$python_bin" ]]; then
  echo "MuJoCo 환경이 없습니다. mujoco/README.md의 설치 명령을 실행하세요." >&2
  exit 1
fi
exec "$python_bin" "$package_dir/run_mujoco.py" "$@"
