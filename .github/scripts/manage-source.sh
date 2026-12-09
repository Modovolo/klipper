#!/usr/bin/env bash
set -euo pipefail

git config user.name 'github-actions[bot]'
git config user.email '41898282+github-actions[bot]@users.noreply.github.com'
git fetch --no-tags origin '+refs/heads/*:refs/remotes/origin/*'
base="refs/remotes/origin/$DEFAULT_BRANCH"
dev=refs/remotes/origin/dev
prod=refs/remotes/origin/prod

case "$OPERATION" in
  sync)
    git fetch --no-tags https://github.com/Klipper3d/klipper.git refs/heads/master
    upstream=$(git rev-parse FETCH_HEAD)
    start=$base
    if git show-ref --verify --quiet "$dev"; then start=$dev; fi
    git checkout --detach "$start"
    git merge --no-edit "$upstream"
    # New upstream modules with the same path must not silently replace a fork extra.
    ancestor=$(git merge-base "$start" "$upstream")
    git diff --no-renames --name-only -z --diff-filter=A "$ancestor" "$start" -- klippy/extras > "$RUNNER_TEMP/fork-extras"
    while IFS= read -r -d '' path; do
      if ! git diff --quiet "$start" HEAD -- "$path"; then
        echo "Review upstream collision at $path; dev was not pushed." >&2
        exit 1
      fi
    done < "$RUNNER_TEMP/fork-extras"
    python3 -m compileall -q klippy
    # First sync seeds missing production from the fork baseline, not the new merge.
    refs=(HEAD:refs/heads/dev)
    if ! git show-ref --verify --quiet "$prod"; then refs+=("$base:refs/heads/prod"); fi
    if ! git push --atomic origin "${refs[@]}"; then
      if ! git diff --quiet "$start" HEAD -- .github/workflows; then
        echo "::error::This merge changes workflow files. If GitHub denied the push for workflows permission, configure SOURCE_BOT_TOKEN with Contents and Workflows write access. No refs were updated."
      fi
      exit 1
    fi
    echo "Synced upstream $upstream into dev at $(git rev-parse HEAD)." >> "$GITHUB_STEP_SUMMARY"
    ;;
  promote)
    [[ "$DEV_SHA" =~ ^[0-9a-f]{40}$ ]] || { echo 'Supply a full dev SHA.' >&2; exit 1; }
    git merge-base --is-ancestor "$DEV_SHA" "$dev"
    if git merge-base --is-ancestor "$DEV_SHA" "$prod"; then
      echo 'Already included in prod.' >> "$GITHUB_STEP_SUMMARY"
      exit 0
    fi
    # Pin the proposal so the next nightly sync cannot expand its scope.
    branch="promotion/$DEV_SHA"
    url=$(gh pr list --base prod --head "$branch" --state open --json url --jq '.[0].url')
    if [[ -z "$url" ]]; then
      git push origin "$DEV_SHA:refs/heads/$branch"
      {
        echo "Promotes dev through $DEV_SHA. Merging changes the production source branch; it does not update printers."
        echo
        echo '### Included commits'
        git log --no-merges --oneline --max-count=50 "$prod..$DEV_SHA"
        echo
        echo '### Change size'
        git diff --shortstat "$prod...$DEV_SHA"
      } > "$RUNNER_TEMP/promotion.md"
      url=$(gh pr create --base prod --head "$branch" --title "Promote dev ${DEV_SHA:0:12} to prod" \
        --body-file "$RUNNER_TEMP/promotion.md")
    fi
    echo "Production promotion: $url" >> "$GITHUB_STEP_SUMMARY"
    ;;
  *) echo "Unknown operation: $OPERATION" >&2; exit 1 ;;
esac
