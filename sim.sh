#!/usr/bin/env bash
set -eo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ "${1:-}" == --help ]]; then
    printf 'Usage: bash sim.sh [0|1|2] [output.mp4]\nDefault output: <project>/sim_digitN.mp4\n'
    exit 0
fi

digit="${1:-1}"
if [[ ! "$digit" =~ ^[012]$ || $# -gt 2 ]]; then
    printf 'Usage: bash sim.sh [0|1|2] [output.mp4]\n' >&2
    exit 2
fi

out="${2:-$root/sim_digit${digit}.mp4}"
if [[ "$out" != /* ]]; then
    out="$PWD/$out"
fi
if [[ ! -r "$root/devel/setup.bash" ]]; then
    printf 'Build the workspace first: bash "%s/build.sh"\n' "$root" >&2
    exit 1
fi

source "$root/devel/setup.bash"
cd "$root/src/course_project"
exec rosrun course_project course_sim --digit "$digit" --out "$out"
