#!/usr/bin/env bash
# Put the pushed code on the robot and get it ready to drive. Run this on your Mac.
# It never switches the motors on. Works with the old bash 3.2 of macOS.
set -euo pipefail

TOOLS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONF="$TOOLS_DIR/robot.conf"
SSH_CMD="${SSH_CMD:-ssh}"       # tests replace this with a fake ssh

usage() {
  cat <<'USAGE'
Usage: tools/deploy.sh --practice | --race [options] [name:=value ...]

  --practice       Get ready to drive WITHOUT waiting for the traffic light
  --race           Get ready for a race attempt (waits for green)
  --branch NAME    Branch to put on the robot (default: the branch you are on)
  --robot NAME     Robot name as you type it after ssh (default: from tools/robot.conf)
  name:=value      Passed on to the launch file, e.g. max_linear:=0.15

Setup, once: create tools/robot.conf (git ignores it) with two lines:
  ROBOT=<name you use after ssh>
  ROBOT_REPO=<repository folder on the robot, relative to its home folder>
USAGE
}

fail() { echo "ERROR: $*" >&2; exit 1; }

ROBOT=""
ROBOT_REPO=""
# shellcheck source=/dev/null
[[ ! -f "$CONF" ]] || source "$CONF"

MODE=""
BRANCH=""
START_ARGS=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --practice|--race)
      [[ -z "$MODE" || "$MODE" == "$1" ]] || fail "choose --practice or --race, not both"
      MODE="$1" ;;
    --branch) BRANCH="${2:?--branch needs a name}"; shift ;;
    --robot)  ROBOT="${2:?--robot needs a name}"; shift ;;
    -h|--help) usage; exit 0 ;;
    --restart-base|--no-checkpoints|--no-record|*:=*) START_ARGS+=("$1") ;;
    *) usage >&2; fail "unknown option $1" ;;
  esac
  shift
done
[[ -n "$MODE" ]] || { usage >&2; fail "choose --practice or --race. There is no default on purpose"; }
[[ -n "$ROBOT" && -n "$ROBOT_REPO" ]] || { usage >&2; fail "ROBOT or ROBOT_REPO is not set in $CONF"; }
[[ "$ROBOT" != -* ]] || fail "strange robot name: $ROBOT"

# --- 1. what is on this Mac must be exactly what is on GitHub ---
cd "$TOOLS_DIR/.."
CURRENT="$(git rev-parse --abbrev-ref HEAD)"
BRANCH="${BRANCH:-$CURRENT}"
[[ "$BRANCH" != HEAD ]] || fail "you are not on a branch, use --branch NAME"
if [[ "$BRANCH" == "$CURRENT" && -n "$(git status --porcelain)" ]]; then
  git status --short
  fail "these changes are not committed, the robot would not get them"
fi
echo "Checking that $BRANCH is pushed..."
git fetch --quiet origin "+refs/heads/$BRANCH:refs/remotes/origin/$BRANCH" \
  || fail "cannot get $BRANCH from GitHub. Not pushed yet? Try: git push -u origin $BRANCH"
COMMIT="$(git rev-parse "refs/remotes/origin/$BRANCH")"
if git show-ref --verify --quiet "refs/heads/$BRANCH"; then
  AHEAD="$(git rev-list --count "$COMMIT..refs/heads/$BRANCH")"
  BEHIND="$(git rev-list --count "refs/heads/$BRANCH..$COMMIT")"
  [[ "$AHEAD" == 0 ]] || fail "$AHEAD commit(s) of $BRANCH are not pushed. Run: git push"
  [[ "$BEHIND" == 0 ]] || fail "GitHub has $BEHIND newer commit(s) of $BRANCH. Run: git pull"
fi

# --- 2. run deploy_on_robot.sh on the robot; it is sent over ssh, so it is always the new one ---
DOMAIN="$(sed -n 's/^ROBOT_DOMAIN=//p' "$TOOLS_DIR/robot-env.bash")"
echo "Deploying $(git log -1 --format='%h %s' "$COMMIT") to $ROBOT"
# printf %q protects the arguments, because ssh passes them through a second shell.
REMOTE_CMD="bash -s --$(printf ' %q' "$ROBOT_REPO" "$BRANCH" "$COMMIT" "$DOMAIN" "$MODE" ${START_ARGS[@]+"${START_ARGS[@]}"})"
"$SSH_CMD" "$ROBOT" "$REMOTE_CMD" <"$TOOLS_DIR/deploy_on_robot.sh" \
  || fail "not ready to drive, see the messages above"

cat <<DONE

Commands for your Mac terminal:
  drive  : ssh -t $ROBOT '$ROBOT_REPO/tools/start_robot.sh --go ${MODE#--}'
  stop   : ssh $ROBOT '$ROBOT_REPO/tools/start_robot.sh --stop'
  copy   : scp -r $ROBOT:runs/run_YYYYMMDD_HHMMSS <folder on the Mac>
DONE
