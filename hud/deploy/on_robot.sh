#!/usr/bin/env bash
# Run ON THE ROBOT. Makes everything start at power-on, with the motors off.
#   hud/deploy/on_robot.sh install   |   uninstall   |   status   |   code
set -e
UNITS="robocar-remote.service robocar-sound.service"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}"
case "$1" in
  install)
    [[ "$HERE" == "$HOME/ros2_rover_contest/hud/deploy" ]] || { echo "ERROR: expected the repository in ~/ros2_rover_contest"; exit 1; }
    [[ -f "$HOME/hud/config.robot.json" ]] || { echo "ERROR: ~/hud/config.robot.json is missing, see hud/README.md"; exit 1; }
    mkdir -p "$HOME/.config/systemd/user"
    for unit in $UNITS; do cp "$HERE/$unit" "$HOME/.config/systemd/user/"; done
    sudo loginctl enable-linger "$USER"     # start at power-on, not only after a login
    systemctl --user daemon-reload
    systemctl --user enable $UNITS
    systemctl --user restart $UNITS
    echo "Installed. The owner code: hud/deploy/on_robot.sh code" ;;
  uninstall)
    systemctl --user disable --now $UNITS
    echo "Off, also after the next power-on. The race code was not touched." ;;
  status)
    systemctl --user --no-pager status $UNITS || true
    journalctl --user --no-pager -n 40 -u robocar-remote -u robocar-sound ;;
  code) cat "$HOME/hud/owner_code.txt" ;;
  *) echo "Usage: hud/deploy/on_robot.sh install | uninstall | status | code"; exit 1 ;;
esac
