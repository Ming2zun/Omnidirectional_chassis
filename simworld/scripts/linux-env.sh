#!/usr/bin/env bash
# Prefer the optional workspace toolchain, otherwise use Node/pnpm from PATH.
_simworld_tools="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)/linux-tools/node_modules/.bin"
if [[ -x "$_simworld_tools/node" && -x "$_simworld_tools/pnpm" ]]; then
  export PATH="$_simworld_tools:$PATH"
fi
unset _simworld_tools
if ! command -v node >/dev/null || ! command -v pnpm >/dev/null; then
  echo '需要 Node.js 24 和 pnpm 11.19.0；安装方法见根目录 README.md。' >&2
  return 1 2>/dev/null || exit 1
fi
if [[ "$(node -p 'process.versions.node.split(".")[0]')" != 24 || "$(pnpm --version)" != 11.19.0 ]]; then
  echo '版本不匹配：本项目使用 Node.js 24 和 pnpm 11.19.0。' >&2
  return 1 2>/dev/null || exit 1
fi
