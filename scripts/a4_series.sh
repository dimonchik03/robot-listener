#!/usr/bin/env bash
# A4 series (docs/baseline-comparison-plan.md, robot_eval/faults.py) on the host:
#   make fault-series RUN=a4_full1 REPEATS=3 STARTS=north,west
#
# - none / temporary / permanent run in chunks of CHUNK episodes on one stack,
#   restarted between chunks (long sessions degrade: SLAM's map->odom lags);
# - every glass episode gets a fresh stack: pushing against the pane with
#   slipping wheels feeds SLAM false odometry and corrupts the map (pilot
#   2026-11-15: the map turned by 52 deg), which must not carry over;
# - before every stack the host must be free of test runners and builds
#   (one heavy job at a time; the hook does not see this simulation);
# - a trial that never started (harness failure) is set aside to
#   episodes.skipped.jsonl and retried, at most MAX_RETRIES times.
set -uo pipefail
cd "$(dirname "$0")/.."

if [ -z "${A4_SERIES_AWAKE:-}" ] && command -v caffeinate >/dev/null 2>&1; then
  A4_SERIES_AWAKE=1 exec caffeinate -i "$0" "$@"
fi

RUN=${RUN:?set RUN=<run id>}
REPEATS=${REPEATS:-3}
STARTS=${STARTS:-north,west}
CHUNK=${CHUNK:-16}
MAX_RETRIES=${MAX_RETRIES:-2}
DIR=ros2_ws/logs/experiments/$RUN
EP=$DIR/episodes.jsonl
N_STARTS=$(echo "$STARTS" | tr ',' '\n' | grep -c .)

log() { echo "$(date '+%H:%M:%S') $*"; }

host_busy() {
  ps -Ao command | grep -Ei 'vitest|jest|pytest|vite build|tsc --|eslint|mypy|npm (run )?(test|build|lint)' \
    | grep -v grep >/dev/null
}

wait_quiet() {
  while host_busy; do log "host busy (tests/builds of another project), waiting"; sleep 60; done
}

fresh_stack() {
  for attempt in 1 2; do
    # Down first: an idle stack still takes ~4 CPUs and would keep the host
    # busy for the very jobs it is waiting for.
    make down >/dev/null 2>&1 || true
    wait_quiet
    if make up >/dev/null 2>&1 && make smoke 2>&1 | tail -1 | grep -q '13/13 passed'; then
      log "fresh stack ready"
      return 0
    fi
    log "stack or smoke failed (attempt $attempt)"
  done
  return 1
}

# done <faults csv>: episodes with an outcome for these faults.
done_count() {
  python3 -I - "$EP" "$1" <<'PY'
import json, sys
path, wanted = sys.argv[1], set(sys.argv[2].split(','))
try:
    rows = [json.loads(l) for l in open(path, encoding='utf-8') if l.strip()]
except OSError:
    rows = []
print(sum(1 for r in rows if r.get('fault') in wanted and not r.get('skipped')))
PY
}

# Trials without an outcome go to episodes.skipped.jsonl, so --resume retries
# them; after MAX_RETRIES set-asides a trial stays skipped.
set_aside() {
  python3 -I - "$EP" "$DIR/episodes.skipped.jsonl" "$MAX_RETRIES" <<'PY'
import json, sys
path, aside_path, max_retries = sys.argv[1], sys.argv[2], int(sys.argv[3])
try:
    rows = [json.loads(l) for l in open(path, encoding='utf-8') if l.strip()]
except OSError:
    sys.exit(0)
try:
    aside = [json.loads(l) for l in open(aside_path, encoding='utf-8') if l.strip()]
except OSError:
    aside = []
counts = {}
for r in aside:
    counts[r['trial_id']] = counts.get(r['trial_id'], 0) + 1
keep, moved = [], []
for r in rows:
    if r.get('skipped') and counts.get(r['trial_id'], 0) < max_retries:
        moved.append(r)
    else:
        keep.append(r)
if moved:
    with open(aside_path, 'a', encoding='utf-8') as f:
        for r in moved:
            f.write(json.dumps(r, ensure_ascii=False) + '\n')
    with open(path, 'w', encoding='utf-8') as f:
        for r in keep:
            f.write(json.dumps(r, ensure_ascii=False) + '\n')
    print('set aside for a retry: %s' % ', '.join(r['trial_id'] for r in moved))
PY
}

# total <n faults>: episodes the series needs for that many faults.
total() { echo $(( $1 * N_STARTS * REPEATS * 2 )); }

run_chunk() {   # run_chunk <faults csv> <limit>
  make fault-trials ARGS="--faults $1 --starts $STARTS --repeats $REPEATS --run-id $RUN --resume --limit $2" \
    || log "runner exited non-zero (errors are recorded per trial)"
  set_aside
}

DOOR=none,temporary,permanent
NEED_DOOR=$(total 3)
NEED_GLASS=$(total 1)
log "series $RUN: $NEED_DOOR door-fault episodes + $NEED_GLASS glass episodes"

stalls=0
while [ "$(done_count $DOOR)" -lt "$NEED_DOOR" ]; do
  before=$(done_count $DOOR)
  fresh_stack || { log "no healthy stack, stopping"; exit 1; }
  run_chunk "$DOOR" "$CHUNK"
  after=$(done_count $DOOR)
  log "door faults: $after / $NEED_DOOR"
  if [ "$after" -le "$before" ]; then
    stalls=$((stalls + 1))
    [ "$stalls" -ge 3 ] && { log "no progress in 3 sessions, stopping"; exit 1; }
  else
    stalls=0
  fi
done

stalls=0
while [ "$(done_count glass)" -lt "$NEED_GLASS" ]; do
  before=$(done_count glass)
  fresh_stack || { log "no healthy stack, stopping"; exit 1; }
  run_chunk glass 1
  after=$(done_count glass)
  log "glass: $after / $NEED_GLASS"
  if [ "$after" -le "$before" ]; then
    stalls=$((stalls + 1))
    [ "$stalls" -ge 3 ] && { log "no progress in 3 sessions, stopping"; exit 1; }
  else
    stalls=0
  fi
done

make down >/dev/null 2>&1 || true
log "series $RUN complete; make analyze RUN=$RUN"
