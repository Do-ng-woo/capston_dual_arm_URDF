#!/usr/bin/env bash
set -euo pipefail
package_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
/usr/bin/python3 "$package_dir/build_gazebo.py" --gui
exec gz sim -r --gui-config "$package_dir/gui.config" "$package_dir/closed_loop_gui.sdf" "$@"
