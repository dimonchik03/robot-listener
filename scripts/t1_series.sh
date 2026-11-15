#!/usr/bin/env bash
# T1 "come here" series (docs/baseline-comparison-plan.md, table A and A2) on the host:
#   make trials-series RUN=t1_full1 REPEATS=3 PER_DISTANCE=7 DISTANCES=1,2,3
#
# T1_HOME (map frame x,y,yaw_deg) fixes the robot's home for the whole run: the
# runner drives there before planning and before every trial. Without it the
# home is wherever make smoke left the robot (by the south wall, few placements).
# T1_TOUR (x,y,yaw_deg:x,y,yaw_deg:...) is a mapping drive at the start of every
# session: a fresh SLAM map holds only what the dock sees, and placements in
# unseen corners would count as unknown floor in the plan and the re-check.
#
# Same rules as the T3 and A4 series (scripts/t3_series.sh):
# - before every stack the host must be free of test runners and builds (one
#   heavy job at a time; the hook does not see this simulation);
# - a fresh stack every CHUNK episodes (8 blocks of B0 / S* / oracle): long
#   sessions degrade, SLAM's map->odom lags and Nav2 starts to abort;
# - a block is compared only within one stack: a block with a trial that never
#   started or left incomplete is set aside WHOLE to episodes.skipped.jsonl and
#   re-run on the next stack, at most MAX_RETRIES times.
# The first session plans the scenarios; later sessions keep them
# (robot_eval/sessions.continue_plan), so the run is one fixed set of trials.
set -uo pipefail
cd "$(dirname "$0")/.."

if [ -z "${T1_SERIES_AWAKE:-}" ] && command -v caffeinate >/dev/null 2>&1; then
  T1_SERIES_AWAKE=1 exec caffeinate -i "$0" "$@"
fi

RUN=${RUN:?set RUN=<run id>}
REPEATS=${REPEATS:-2}
PER_DISTANCE=${PER_DISTANCE:-7}
DISTANCES=${DISTANCES:-1,2,3}
SEED=${SEED:-20261114}
CHUNK=${CHUNK:-24}
MAX_RETRIES=${MAX_RETRIES:-2}
VARIANTS=${VARIANTS:-B0,S,ORACLE}
T1_HOME=${T1_HOME:-}
T1_TOUR=${T1_TOUR:-}
HOME_ARG="${T1_HOME:+--home=$T1_HOME} ${T1_TOUR:+--tour=$T1_TOUR}"
DIR=ros2_ws/logs/experiments/$RUN
EP=$DIR/episodes.jsonl
N_VARIANTS=$(echo "$VARIANTS" | tr ',' '\n' | grep -c .)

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

# Trials with a record: run, or skipped for good (set aside MAX_RETRIES times).
record_count() {
  python3 -I - "$EP" <<'PY'
import json, sys
try:
    rows = [json.loads(l) for l in open(sys.argv[1], encoding='utf-8') if l.strip()]
except OSError:
    rows = []
print(len(rows))
PY
}

# Trials the run's plan holds (0 until the first session has planned).
needed() {
  python3 -I - "$DIR/scenarios.json" "$REPEATS" <<'PY'
import json, sys
try:
    plan = json.load(open(sys.argv[1], encoding='utf-8'))
except (OSError, ValueError):
    print(0)
    sys.exit(0)
print(len(plan.get('scenarios') or []) * int(sys.argv[2]) * len(plan.get('variants') or [])
      * len(plan.get('sigmas') or [1]))
PY
}

# Blocks with a skipped trial, or fewer trials than variants, go aside whole:
# their pairs must come from one stack. The block is the trial id without its
# variant (robot_eval/sessions.block_key): a record of a trial that raised has
# no 'block' field. A block went aside as often as its most-moved trial did.
set_aside() {
  python3 -I - "$EP" "$DIR/episodes.skipped.jsonl" "$MAX_RETRIES" "$N_VARIANTS" <<'PY'
import json, sys
path, aside_path, max_retries, n_variants = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4])


def block_of(r):
    t, v = r['trial_id'], r.get('variant')
    return t[:-len(v) - 1] if v and t.endswith('_' + v) else t.rsplit('_', 1)[0]


try:
    rows = [json.loads(l) for l in open(path, encoding='utf-8') if l.strip()]
except OSError:
    sys.exit(0)
try:
    aside = [json.loads(l) for l in open(aside_path, encoding='utf-8') if l.strip()]
except OSError:
    aside = []
per_trial = {}
for r in aside:
    per_trial[r['trial_id']] = per_trial.get(r['trial_id'], 0) + 1
retries = {}
for r in aside:
    b = block_of(r)
    retries[b] = max(retries.get(b, 0), per_trial[r['trial_id']])
blocks = {}
for r in rows:
    blocks.setdefault(block_of(r), []).append(r)
bad = {b for b, rs in blocks.items()
       if (any(r.get('skipped') for r in rs) or len(rs) < n_variants)
       and retries.get(b, 0) < max_retries}
if not bad:
    sys.exit(0)
keep = [r for r in rows if block_of(r) not in bad]
moved = [r for r in rows if block_of(r) in bad]
with open(aside_path, 'a', encoding='utf-8') as f:
    for r in moved:
        f.write(json.dumps(r, ensure_ascii=False) + '\n')
with open(path, 'w', encoding='utf-8') as f:
    for r in keep:
        f.write(json.dumps(r, ensure_ascii=False) + '\n')
print('set aside for a re-run: %s' % ', '.join(sorted(bad)))
PY
}

log "series $RUN: distances $DISTANCES x $PER_DISTANCE bearings x $REPEATS repeats x $VARIANTS, home ${T1_HOME:-as left by smoke}, tour ${T1_TOUR:-none}"
stalls=0
while :; do
  need=$(needed)
  if [ "$need" -gt 0 ] && [ "$(record_count)" -ge "$need" ]; then
    break
  fi
  before=$(record_count)
  fresh_stack || { log "no healthy stack, stopping"; exit 1; }
  make trials ARGS="--distances $DISTANCES --per-distance $PER_DISTANCE --repeats $REPEATS --seed $SEED --variants $VARIANTS $HOME_ARG --run-id $RUN --resume --limit $CHUNK" \
    || log "runner exited non-zero (errors are recorded per trial)"
  set_aside
  after=$(record_count)
  log "episodes: $after / $(needed)"
  if [ "$after" -le "$before" ]; then
    stalls=$((stalls + 1))
    [ "$stalls" -ge 3 ] && { log "no progress in 3 sessions, stopping"; exit 1; }
  else
    stalls=0
  fi
done

make down >/dev/null 2>&1 || true
log "series $RUN complete; make analyze RUN=$RUN"
