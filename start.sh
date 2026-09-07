#!/usr/bin/env bash
set -euo pipefail
simworld_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/simworld"
cd "$simworld_root"
if [[ "${1:-}" == '--ros' ]]; then
 shift
 exec "$simworld_root/../ros_ws/start.sh" "$@"
fi
source scripts/linux-env.sh
exec node scripts/start-server.mjs "$@"
