#!/usr/bin/env bash
# Report why a reviewed branch is kept. Exit 1: kept. Exit 2: bad usage.

if [ "$#" -ne 2 ] || [ -z "$1" ] || [ -z "$2" ]; then
  echo "usage: prune-branch.sh <branch> <reviewed-sha>" >&2
  exit 2
fi

# A checkout can attach a worktree's HEAD without changing the branch tip.
# Git offers no repository-wide lock shared by pruning, checkout, and worktree
# creation, so a worktree snapshot cannot establish exclusive access.
printf 'KEEP %s (reviewed %s): cannot establish exclusive checkout access\n' "$1" "$2" >&2
exit 1
