#!/bin/sh
# Copy Roz's cycle logs and the web URC's recordings from the Pi into Roz/logs (local only, not in
# git; Dropbox shares it between the machines). Only new or changed files are copied.
#
#   python/tools/pull_logs.sh                 # runs and videos
#   python/tools/pull_logs.sh --move-videos   # and delete each video from the Pi once it's here
#
# ROZ_PI names the Pi (default pi@192.168.68.78). A recording still being sent (.part) waits.
set -e
PI=${ROZ_PI:-pi@192.168.68.78}
LOGS=$(cd "$(dirname "$0")/../.." && pwd)/logs
MOVE=
[ "$1" = "--move-videos" ] && MOVE=--remove-source-files
mkdir -p "$LOGS/runs" "$LOGS/videos"
echo "runs -> $LOGS/runs"
rsync -a --info=stats0 "$PI:roz-py/logs/runs/" "$LOGS/runs/"
if ssh -o BatchMode=yes "$PI" test -d roz-py/logs/videos 2>/dev/null; then
  echo "videos -> $LOGS/videos"
  rsync -a --info=progress2,stats0 --exclude='*.part' $MOVE "$PI:roz-py/logs/videos/" "$LOGS/videos/"
else
  echo "no videos on the Pi yet"
fi
