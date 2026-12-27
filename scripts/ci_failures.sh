#!/usr/bin/env bash
# Print WHY a CI run failed: the failing test ids, the pytest summary, and the
# tail of the failing step, plus the line to rerun just those tests locally.
#
#   scripts/ci_failures.sh            # latest run on the current branch
#   scripts/ci_failures.sh 86         # latest run of PR #86  (numbers < 1e6 are PRs)
#   scripts/ci_failures.sh 50952064501  # a run id
#
# Why this exists: `gh run view --log-failed` printed only the step list for
# this repo's runs (2026-12-25), never the test names, so agents saw "make ci
# failed" and nothing to act on. The job log via the API always has them.
set -euo pipefail
cd "$(dirname "$0")/.."
repo=$(gh repo view --json nameWithOwner -q .nameWithOwner)
arg=${1:-}

if [[ -z $arg ]]; then
  branch=$(git rev-parse --abbrev-ref HEAD)
  run=$(gh run list -R "$repo" --branch "$branch" --limit 1 --json databaseId -q '.[0].databaseId')
elif (( arg < 1000000 )); then
  branch=$(gh pr view "$arg" -R "$repo" --json headRefName -q .headRefName)
  run=$(gh run list -R "$repo" --branch "$branch" --limit 1 --json databaseId -q '.[0].databaseId')
else
  run=$arg
fi
[[ -n ${run:-} ]] || { echo "ci_failures: no run found" >&2; exit 2; }

read -r status conclusion url < <(gh run view "$run" -R "$repo" --json status,conclusion,url -q '"\(.status) \(.conclusion) \(.url)"')
echo "run $run: $status ${conclusion:-} $url"
if [[ $status != completed ]]; then echo "still running; the offline job takes ~6-10 min"; exit 0; fi
[[ $conclusion == success ]] && exit 0

log=$(mktemp); trap 'rm -f "$log"' EXIT
for job in $(gh api "repos/$repo/actions/runs/$run/jobs" -q '.jobs[] | select(.conclusion=="failure") | .id'); do
  gh api "repos/$repo/actions/jobs/$job/logs" | sed -E 's/^[0-9T:.-]+Z //' >> "$log"
done

failed=$(grep -E '^(FAILED|ERROR) ' "$log" | sed -E 's/^(FAILED|ERROR) //; s/ - .*//' | sort -u || true)
if [[ -n $failed ]]; then
  echo; echo "failing tests:"; sed 's/^/  /' <<<"$failed"
  echo; sed -n '/short test summary/,/^make: /p' "$log" | grep -vE '^(FAILED|ERROR) ' | tail -5
  echo; echo "rerun locally:"
  echo "  /usr/bin/python3 -m pytest $(tr '\n' ' ' <<<"$failed")"
  echo; echo "first failure in full:"
  awk '/^_{5,} .* _{5,}$/{n++} n==1' "$log" | head -60
else
  echo; echo "no pytest failures; last 40 lines of the failing step:"
  grep -v '^\[command\]\|^##\[group\]\|^##\[endgroup\]' "$log" | grep -B40 -m1 'Process completed with exit code' || tail -40 "$log"
fi
