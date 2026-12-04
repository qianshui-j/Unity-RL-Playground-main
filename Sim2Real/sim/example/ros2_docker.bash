#!/usr/bin/env bash
# Run the Humble workspace inside Docker (for Ubuntu 24.04 hosts without native Humble).
# Player and the Zenoh bridge stay on the host; this container uses network_mode: host.
set -eo pipefail
example_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
repo_root=$(cd -- "$example_root/.." && pwd)
compose_file="$example_root/docker/compose.yml"
# Container-side ASCII mount (host path may contain non-ASCII characters).
container_root=/workspace/x02-eldercare
workspace="$container_root/example/ros2_ws"
command=${1:-help}
if [[ $# -gt 0 ]]; then shift; fi

if [[ "$command" == help || "$command" == --help || "$command" == -h ]]; then
    cat <<'USAGE'
Usage: bash example/ros2_docker.bash COMMAND [ARGS...]
  build [colcon options]  Build the image if needed, then colcon build in Docker
  shell                   Open a Humble shell in the algorithm container
  exec COMMAND ...        Run a command in that environment
  sim [launch options]    Start the full delivery services
  check                   Show the workspace and installed package locations
  image                   Build or rebuild the x02-eldercare-humble image only
Ubuntu 24.04 host Player + Docker Humble. On Ubuntu 22.04 prefer example/ros2_humble.bash.
USAGE
    exit 0
fi

command -v docker >/dev/null || { echo 'Docker is required.' >&2; exit 1; }
docker compose version >/dev/null 2>&1 || { echo 'Docker Compose plugin is required.' >&2; exit 1; }

export X02_REPOSITORY_ROOT="$repo_root"
export X02_SIM_DOMAIN_ID="${X02_SIM_DOMAIN_ID:-70}"
export X02_DOCKER_UID="${X02_DOCKER_UID:-$(id -u)}"
export X02_DOCKER_GID="${X02_DOCKER_GID:-$(id -g)}"
# Optional mirror, e.g. dockerproxy.net/library/ros:humble
export X02_ROS_BASE_IMAGE="${X02_ROS_BASE_IMAGE:-ros:humble}"
mkdir -p "$example_root/docker/.home"

compose=(docker compose -f "$compose_file")

ensure_image() {
    if ! docker image inspect x02-eldercare-humble:latest >/dev/null 2>&1; then
        "${compose[@]}" build humble
    fi
}

run_container() {
    ensure_image
    "${compose[@]}" run --rm --no-deps humble "$@"
}

case "$command" in
    image)
        exec "${compose[@]}" build "$@" humble
        ;;
    build)
        export MAKEFLAGS="${MAKEFLAGS:--j2}"
        run_container bash --noprofile --norc -c \
            'python3 verify_source.py && colcon build "$@"' bash "$@"
        ;;
    shell)
        exec "${compose[@]}" run --rm --no-deps humble bash --noprofile --norc
        ;;
    exec)
        [[ $# -gt 0 ]] || { echo 'exec requires a command.' >&2; exit 2; }
        run_container "$@"
        ;;
    sim)
        export ROS_DOMAIN_ID="${X02_SIM_DOMAIN_ID:-70}"
        run_container ros2 launch eldercare_delivery services.launch.py "$@"
        ;;
    check)
        run_container bash --noprofile --norc -c \
            'printf "workspace=%s\nROS_DISTRO=%s\n" "$1" "$ROS_DISTRO"
             for package in aimdk_msgs x2_grasp eldercare_delivery; do
                 ros2 pkg prefix "$package"
             done' bash "$workspace"
        ;;
    *)
        echo "Unknown command: $command" >&2
        exit 2
        ;;
esac
