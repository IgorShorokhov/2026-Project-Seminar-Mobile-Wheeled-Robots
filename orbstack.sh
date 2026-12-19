#!/bin/sh
export PATH="$HOME/.orbstack/bin:$PATH"
cd "$(dirname "$0")" || exit 1
export HOST_XAUTHORITY=/dev/null
C="docker compose --env-file .env --env-file .env.local -f docker-compose.yaml -f docker-compose.orbstack.yaml"
case "$1" in
  build) $C build ;;
  up) $C up -d ;;
  shell) $C exec -it ros2-base zsh ;;
  foxglove) $C exec -it ros2-base zsh -ic 'ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:=38765' ;;
  down) $C down ;;
  *) echo "usage: $0 build|up|shell|foxglove|down"; exit 1 ;;
esac
