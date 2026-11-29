#!/usr/bin/env bash
set -euo pipefail

here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
image=${1:-${UAVLNQ_IMAGE:-uavlnq:desktop}}
data=${UAVLNQ_DATA_DIR:-$here/uavlnq-docker-data}

die() { printf '%s\n' "$*" >&2; exit 1; }

[[ $# -le 1 && "$image" != -* ]] || die "Usage: $0 [image:tag]"
command -v docker >/dev/null || die "Docker is required."
command -v xauth >/dev/null || die "The X11 desktop requires xauth."
[[ ${DISPLAY:-} == :* && -d /tmp/.X11-unix ]] || die "Open UAVLnQ from a local Linux X11 or XWayland desktop."
if [[ "$image" == uavlnq:desktop ]] && ! docker image inspect "$image" >/dev/null 2>&1; then
    die "Build uavlnq:desktop from desktop/Dockerfile or supply a published image tag."
fi

auth=$(mktemp)
trap 'rm -f -- "$auth"' EXIT
xauth -i nlist "$DISPLAY" | sed 's/^..../ffff/' | xauth -f "$auth" nmerge - \
    || die "Could not copy an X11 cookie for $DISPLAY."
[[ -s "$auth" ]] || die "Could not read an X11 cookie for $DISPLAY."

mkdir -p -- "$data"
data=$(cd -- "$data" && pwd -P)
printf 'UAVLnQ data: %s\n' "$data"
docker run --rm --platform linux/amd64 --network none --cap-drop ALL \
    --security-opt=no-new-privileges --user "$(id -u):$(id -g)" --shm-size=256m \
    --env DISPLAY --env XAUTHORITY=/tmp/uavlnq-xauthority \
    --mount "type=bind,src=$auth,dst=/tmp/uavlnq-xauthority,readonly" \
    --mount type=bind,src=/tmp/.X11-unix,dst=/tmp/.X11-unix,readonly \
    --mount "type=bind,src=$data,dst=/data" "$image"
