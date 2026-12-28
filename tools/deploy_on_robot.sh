#!/usr/bin/env bash
# The part of deploy.sh that runs on the robot. deploy.sh sends it over ssh; do not run it by hand.
# Everything is inside main, so bash has read the whole script before git changes any files.
set -eo pipefail

ROS_SETUP="${ROS_SETUP:-/opt/ros/lyrical/setup.bash}"   # tests replace this

fail() { echo "ROBOT ERROR: $*" >&2; exit 1; }

# Refuse unless we are sure that control is off.
check_control_off() {
  pgrep -f 'lib/rover_contest/mavlink_bridge' >/dev/null || return 0     # no bridge: nothing can drive
  local status
  status="$(timeout 10 ros2 topic echo --once --full-length --field data \
    /mavlink/status std_msgs/msg/String 2>/dev/null)" || true
  case "$status" in
    *'"enabled": false'*) return 0 ;;
    *'"enabled": true'*)  fail "CONTROL IS ON, the rover may be driving. Nothing was changed. Stop it first" ;;
    *) fail "the bridge is running but sends no status on ROS domain $ROS_DOMAIN_ID, so I cannot tell
  whether the rover is driving. Nothing was changed. If it stands still: tools/start_robot.sh --stop" ;;
  esac
}

build() {
  # colcon does not notice Python mistakes, so compile the files too.
  git ls-files 'src/rover_contest/*.py' 'tools/*.py' | xargs python3 -m py_compile \
    && colcon build --symlink-install --packages-select rover_contest --cmake-args -DBUILD_TESTING=OFF
}

restore_checkout() {
  if [[ "$OLD_BRANCH" != HEAD && "$(git rev-parse "refs/heads/$OLD_BRANCH")" == "$OLD_COMMIT" ]]; then
    git switch --quiet "$OLD_BRANCH"
  else
    git switch --quiet --detach "$OLD_COMMIT"
  fi || fail "could not go back to ${OLD_COMMIT:0:7}! The folder has the WRONG version. Do not restart the rover software"
}

# With --symlink-install the installed files are links to the source folder. So after a failed
# build the source must go back too, or the next restart would run the broken version.
go_back() {
  echo "BUILD FAILED. Going back to $OLD_BRANCH ${OLD_COMMIT:0:7}" >&2
  restore_checkout
  rm -f "$BUILT_FILE"
  if build; then
    git rev-parse HEAD >"$BUILT_FILE"
    fail "the new version does not build. The old one is back and was not restarted"
  fi
  fail "the new version does not build, and rebuilding the old one failed too.
  What was running still runs, but do not restart it before this is fixed"
}

main() {
  local repo="$1" branch="$2" commit="$3" mode="$5"
  export ROS_DOMAIN_ID="$4"
  shift 5
  cd "$repo" || fail "no folder $repo on the robot, check ROBOT_REPO in tools/robot.conf"
  # shellcheck source=/dev/null
  source "$ROS_SETUP"
  # shellcheck source=/dev/null
  [[ ! -f "$HOME/ardu_ws/install/setup.bash" ]] || source "$HOME/ardu_ws/install/setup.bash"

  # --- checks: nothing is changed until all of them pass ---
  check_control_off
  if [[ -n "$(git status --porcelain --untracked-files=no)" ]]; then
    git status --short
    git --no-pager diff --stat HEAD
    fail "someone changed files on the robot (list above). Nothing was changed.
  Talk to your team, then commit or undo those changes on the robot"
  fi
  OLD_BRANCH="$(git rev-parse --abbrev-ref HEAD)"
  OLD_COMMIT="$(git rev-parse HEAD)"
  if [[ "$OLD_BRANCH" == HEAD && -z "$(git for-each-ref --contains HEAD)" ]]; then
    fail "commit ${OLD_COMMIT:0:7} on the robot is not on any branch and would get lost. Nothing was changed"
  fi
  GIT_TERMINAL_PROMPT=0 git fetch --quiet origin "+refs/heads/$branch:refs/remotes/origin/$branch" \
    || fail "the robot cannot reach GitHub. Nothing was changed"
  [[ "$(git rev-parse "refs/remotes/origin/$branch")" == "$commit" ]] \
    || fail "$branch on GitHub is not the commit you checked on the Mac. Nothing was changed. Try again"
  if git show-ref --verify --quiet "refs/heads/$branch" \
      && ! git merge-base --is-ancestor "refs/heads/$branch" "$commit"; then
    git --no-pager log --oneline "$commit..refs/heads/$branch"
    fail "$branch on the robot has commits that are not on GitHub (list above). Nothing was changed"
  fi

  # --- switch to the new code ---
  if git show-ref --verify --quiet "refs/heads/$branch"; then
    git switch --quiet "$branch" && git merge --quiet --ff-only "$commit"
  else
    git switch --quiet -c "$branch" --track "origin/$branch"
  fi || {
    restore_checkout
    fail "git could not switch to $branch, see above. The old version is back and was not restarted"
  }
  echo "Robot code: ${OLD_COMMIT:0:7} -> $(git log -1 --format='%h %s')"

  # --- build only if needed ---
  # Edited Python files work at once because of the links. New, deleted or renamed files and
  # setup changes need a build. Compare with the last built commit, not with the last deploy.
  BUILT_FILE=install/.built_commit
  local built changes
  built="$(cat "$BUILT_FILE" 2>/dev/null)" || true
  if [[ -n "$built" ]] && git cat-file -e "$built^{commit}" 2>/dev/null; then
    changes="$(git diff --name-only --no-renames --diff-filter=AD "$built" HEAD -- src/rover_contest
      git diff --name-only "$built" HEAD -- src/rover_contest/setup.py \
        src/rover_contest/setup.cfg src/rover_contest/package.xml)"
  else
    changes="(first deploy)"
  fi
  if [[ -n "$changes" ]]; then
    echo "Building because of:" "$changes"
    build || go_back
    git rev-parse HEAD >"$BUILT_FILE"
  else
    echo "No build needed"
    git ls-files 'src/rover_contest/*.py' 'tools/*.py' | xargs python3 -m py_compile || go_back
  fi

  # --- restart the driving code; start_robot.sh checks again that control is off ---
  tools/start_robot.sh "$mode" "$@" \
    || fail "the new code is on the robot, but it is not ready to drive (see above).
  The previous version was: $OLD_BRANCH ${OLD_COMMIT:0:7}"
}

main "$@" </dev/null
exit
