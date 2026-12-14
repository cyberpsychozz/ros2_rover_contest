#!/usr/bin/env bash
set -euo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
dest="$root/src/vendor/my_robot"
revision=6422b6f069e86c0125b67d6358e99c36fb731168

if [[ ! -e "$dest" ]]; then
    mkdir -p "$root/src/vendor"
    git clone --single-branch --branch competition https://github.com/virusapex/my_robot.git "$dest"
    git -C "$dest" switch --detach "$revision"
fi

if [[ "$(git -C "$dest" rev-parse --show-toplevel)" != "$dest" ||
      "$(git -C "$dest" rev-parse HEAD)" != "$revision" ||
      -n "$(git -C "$dest" status --porcelain --untracked-files=no)" ]]; then
    printf 'Expected clean simulator revision %s at %s\n' "$revision" "$dest" >&2
    exit 1
fi
printf 'Simulator ready at %s (%s)\n' "$dest" "$revision"
