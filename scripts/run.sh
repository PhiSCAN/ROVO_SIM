#!/bin/bash

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(dirname "${SCRIPT_DIR}")"

# Copy the SSH-forwarded display cookie into a private file with a wildcard
# host entry. The forwarded display uses localhost in Docker, while SSH stores
# the cookie under the host's local display name.
HOST_XAUTHORITY="${XAUTHORITY:-${HOME}/.Xauthority}"
XAUTHORITY="${PROJECT_DIR}/.docker.xauthority"
umask 077
: > "${XAUTHORITY}"
if [ -n "${DISPLAY:-}" ]; then
  if [ ! -r "${HOST_XAUTHORITY}" ]; then
    echo "X11 authority file is not readable: ${HOST_XAUTHORITY}" >&2
    exit 1
  fi
  if ! xauth -f "${HOST_XAUTHORITY}" nlist "${DISPLAY}" | \
      sed 's/^..../ffff/' | xauth -f "${XAUTHORITY}" nmerge -; then
    echo "Could not copy the X11 cookie for ${DISPLAY}." >&2
    exit 1
  fi
  if [ ! -s "${XAUTHORITY}" ]; then
    echo "No X11 cookie found for ${DISPLAY} in ${HOST_XAUTHORITY}." >&2
    exit 1
  fi
else
  echo "No DISPLAY detected; starting container without X11 access."
fi
export XAUTHORITY

# Stop any existing containers
cd "${PROJECT_DIR}" && docker compose down --timeout 0 2>/dev/null || true

xhost +local: >/dev/null 2>&1 || true

# Gazebo Fuel model cache vendored in-repo (gz_cache/) and mounted via docker-compose
mkdir -p "${PROJECT_DIR}/gz_cache"

cd "${PROJECT_DIR}" && use_sim_time=true docker compose up -d --build
