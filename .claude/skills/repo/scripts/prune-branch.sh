#!/usr/bin/env bash
# Delete a local branch only if it still points at the reviewed commit.
# Usage: prune-branch.sh <branch> <reviewed-sha> <-d|-D>
# Exit 0: deleted. Exit 1: branch kept. Exit 2: bad usage.
#
# `git branch -d/-D` takes no expected old value, so a branch that advances
# after a separate tip check would still be deleted. `git update-ref -d` with
# the reviewed SHA compares and deletes under one ref lock. It skips the
# refusals `git branch` makes, so they are repeated here.

if [ "$#" -ne 3 ] || [ -z "$1" ] || [ -z "$2" ] ||
   { [ "$3" != -d ] && [ "$3" != -D ]; }; then
  echo "usage: prune-branch.sh <branch> <reviewed-sha> <-d|-D>" >&2
  exit 2
fi
branch=$1 sha=$2 flag=$3
ref="refs/heads/$branch"

keep() {
  echo "KEEP $branch: unverifiable: $1" >&2
  exit 1
}

trees=$(git worktree list --porcelain) &&
  common=$(git rev-parse --git-common-dir) &&
  busy=$(find "$common" -maxdepth 3 \
    \( -name rebase-merge -o -name rebase-apply -o -name BISECT_START \)) ||
  keep "cannot inspect worktrees"
if grep -qxF "branch $ref" <<<"$trees"; then
  keep "checked out in a worktree"
fi
# A rebasing or bisecting worktree is detached, so the listing above does not
# name its branch. Keep everything until the operation is finished.
[ -z "$busy" ] || keep "a rebase or bisect is in progress"

if [ "$flag" = -d ]; then
  base=$(git rev-parse -q --verify "$branch@{upstream}") || base=HEAD
  git merge-base --is-ancestor "$sha" "$base" || keep "not fully merged"
fi

git update-ref --no-deref -d "$ref" "$sha" ||
  keep "branch tip changed or could not be read"
echo "Deleted branch $branch (was $sha)"
git config --remove-section "branch.$branch" 2>/dev/null || true
