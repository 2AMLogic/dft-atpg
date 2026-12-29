"""Exercise the published branch-prune steps in disposable repositories."""

import json
import os
import pathlib
import re
import shutil
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parent.parent
SCRIPT = ".claude/skills/repo/scripts/prune-branch.sh"
ENTRY_POINTS = (
    ".claude/commands/repo/branches.md",
    ".agents/skills/repo-branches/SKILL.md",
)


RESET_ENTRY_POINTS = (
    ".claude/commands/repo/reset.md",
    ".agents/skills/repo-reset/SKILL.md",
)
CALLERS = (
    ".claude/commands/repo/all.md",
    ".agents/skills/repo-all/SKILL.md",
    ".claude/commands/repo/handoff.md",
    ".agents/skills/repo-handoff/SKILL.md",
    ".claude/skills/repo/references/branches-commit-lookup.md",
    ".agents/skills/repo/references/branches-commit-lookup.md",
)
HANDOFF_ENTRY_POINTS = (
    ".claude/commands/repo/handoff.md",
    ".agents/skills/repo-handoff/SKILL.md",
)
HANDOFF_HOOK = ".claude/skills/repo/hooks/session-start-handoff.sh"


class PruneBranchTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.tmp = pathlib.Path(tmp.name)
        self.repo = self.tmp / "repo"
        self.git("init", "-q", "-b", "main", str(self.repo), cwd=self.tmp)
        self.commit("base")
        self.git("switch", "-q", "-c", "topic")
        self.reviewed = self.commit("reviewed")
        self.git("switch", "-q", "main")
        self.git("merge", "-q", "--ff-only", "topic")
        helper = self.repo / SCRIPT
        helper.parent.mkdir(parents=True)
        shutil.copyfile(ROOT / SCRIPT, helper)

    def git(self, *args, cwd=None):
        return subprocess.run(
            ["git", "-c", "user.name=t", "-c", "user.email=t@example.invalid",
             "-c", "commit.gpgsign=false", *args],
            cwd=cwd or self.repo, check=True, capture_output=True, text=True,
        ).stdout.strip()

    def commit(self, message):
        self.git("commit", "-q", "--allow-empty", "-m", message)
        return self.git("rev-parse", "HEAD")

    def assert_prune_keeps(self, expected_tip):
        for entry_point in ENTRY_POINTS:
            with self.subTest(entry_point=entry_point):
                text = (ROOT / entry_point).read_text()
                _, heading, section = text.partition("#### 5d. Branch pruning\n")
                self.assertTrue(heading, "Missing branch-prune step")
                _, start, fenced = section.partition("```bash\n")
                command, end, _ = fenced.partition("\n```")
                self.assertTrue(start and end, "Missing branch-prune command")
                command = command.replace("<branch-sha>", self.reviewed)
                result = subprocess.run(
                    ["bash", "-c", "branch=topic\n" + command],
                    cwd=self.repo, capture_output=True, text=True, check=False,
                )
                self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
                self.assertIn(f"KEEP topic (reviewed {self.reviewed})", result.stderr)
                self.assertIn("exclusive checkout access", result.stderr)
                self.assertEqual(
                    self.git("rev-parse", "--verify", "refs/heads/topic"), expected_tip,
                )

    def test_overridden_files_are_pinned(self):
        pins = {
            line.partition("#")[0].strip()
            for line in (ROOT / ".repo/resync-ignore").read_text().splitlines()
        }
        for path in ENTRY_POINTS + RESET_ENTRY_POINTS + CALLERS:
            self.assertIn(path, pins)

    def test_keeps_fully_merged_branch_even_without_linked_worktrees(self):
        self.assert_prune_keeps(self.reviewed)

    def test_keeps_branch_advanced_after_confirmation(self):
        self.git("switch", "-q", "topic")
        newer = self.commit("unreviewed")
        self.git("switch", "-q", "main")
        self.assert_prune_keeps(newer)

    def test_keeps_branch_checked_out_after_worktree_snapshot(self):
        worktree = self.tmp / "linked"
        self.git("worktree", "add", "-q", "--detach", str(worktree), "main")
        snapshot = self.git("worktree", "list", "--porcelain")
        self.assertNotIn("branch refs/heads/topic", snapshot.splitlines())

        self.git("switch", "-q", "topic", cwd=worktree)
        self.assert_prune_keeps(self.reviewed)
        self.assertEqual(self.git("symbolic-ref", "HEAD", cwd=worktree), "refs/heads/topic")
        self.assertEqual(self.git("rev-parse", "--verify", "HEAD", cwd=worktree), self.reviewed)

    def test_branch_named_like_operation_state_does_not_report_a_rebase(self):
        self.git("branch", "rebase-merge")
        self.assert_prune_keeps(self.reviewed)

    def check_worktree(self, entry_point, path, note_before_git_remove):
        """Run the published worktree step, writing a note ahead of any removal."""
        text = (ROOT / entry_point).read_text()
        _, start, fenced = text.partition("```bash\nrc=0; wt_status=")
        body, end, _ = fenced.partition("\n```")
        self.assertTrue(start and end, "Missing worktree-check command")
        command = ("rc=0; wt_status=" + body).replace("<path>", str(path))
        # A handoff that finishes after the note check, just before Git removes.
        interpose = (
            'git() { if [ "$1 $2" = "worktree remove" ]; then '
            f'mkdir -p "{note_before_git_remove.parent}"; '
            f'echo late > "{note_before_git_remove}"; fi; command git "$@"; }}\n'
        )
        return subprocess.run(
            ["bash", "-c", interpose + command],
            cwd=self.repo, capture_output=True, text=True, check=True,
        ).stdout

    def test_worktree_check_keeps_pending_and_clean_worktrees(self):
        (self.repo / ".git/info/exclude").write_text("/.claude/handoff.md\n")
        for index, entry_point in enumerate(ENTRY_POINTS):
            with self.subTest(entry_point=entry_point):
                pending = self.tmp / f"pending-{index}"
                clean = self.tmp / f"clean-{index}"
                for path in (pending, clean):
                    self.git("worktree", "add", "-q", "--detach", str(path), "main")
                note = pending / ".claude/handoff.md"
                note.parent.mkdir(exist_ok=True)
                note.write_text("pending\n")
                self.assertEqual(self.git("status", "--porcelain", cwd=pending), "")

                out = self.check_worktree(entry_point, pending, note)
                self.assertIn("pending handoff note", out)
                self.assertEqual(note.read_text(), "pending\n")

                late = clean / ".claude/handoff.md"
                out = self.check_worktree(entry_point, clean, late)
                self.assertIn("candidate for manual removal", out)
                self.assertTrue(clean.is_dir())
                # The writer finishes after the step: its directory still exists.
                late.parent.mkdir(exist_ok=True)
                late.write_text("late\n")
                self.assertEqual(late.read_text(), "late\n")

    def test_worktree_check_sees_untracked_files_hidden_by_config(self):
        self.git("config", "status.showUntrackedFiles", "no")
        for index, entry_point in enumerate(ENTRY_POINTS):
            with self.subTest(entry_point=entry_point):
                path = self.tmp / f"untracked-{index}"
                self.git("worktree", "add", "-q", "--detach", str(path), "main")
                (path / "new-module.rs").write_text("unsaved\n")
                out = self.check_worktree(entry_point, path, path / ".claude/handoff.md")
                self.assertIn("uncommitted changes", out)
                self.assertNotIn("candidate for manual removal", out)

    def test_handoff_note_survives_linked_worktree_removal(self):
        (self.repo / ".git/info/exclude").write_text("/.claude/handoff.md\n")
        env = {k: v for k, v in os.environ.items()
               if k not in ("LOOM_ROLE", "REPO_HANDOFF_SIBLING_ROOT", "CLAUDE_PROJECT_DIR")}
        primary = self.repo.resolve()
        for index, entry_point in enumerate(HANDOFF_ENTRY_POINTS):
            with self.subTest(entry_point=entry_point):
                linked = self.tmp / f"linked-{index}"
                self.git("worktree", "add", "-q", "--detach", str(linked), "main")
                text = (ROOT / entry_point).read_text()
                _, start, fenced = text.partition("```bash\n   NOTE_ROOT=")
                body, end, _ = fenced.partition("\n   ```")
                self.assertTrue(start and end, "Missing note-destination command")
                result = subprocess.run(
                    ["bash", "-c", "NOTE_ROOT=" + body], cwd=linked, env=env,
                    capture_output=True, text=True, check=True,
                )
                note_root = pathlib.Path(result.stdout.strip().removeprefix("NOTE_ROOT="))
                self.assertEqual(note_root, primary)
                note = note_root / ".claude/handoff.md"
                note.parent.mkdir(exist_ok=True)
                note.write_text(f"resume-marker-{index}\n")

                self.git("worktree", "remove", str(linked))
                payload = json.dumps({"cwd": str(primary), "source": "startup"})
                result = subprocess.run(
                    ["bash", str(ROOT / HANDOFF_HOOK)], input=payload, env=env,
                    capture_output=True, text=True, check=True,
                )
                self.assertIn(f"resume-marker-{index}", result.stdout)

    def test_branches_command_publishes_no_worktree_removal(self):
        for entry_point in ENTRY_POINTS:
            with self.subTest(entry_point=entry_point):
                text = (ROOT / entry_point).read_text()
                for fenced in re.findall(r"```bash\n(.*?)\n```", text, re.S):
                    self.assertNotIn("worktree remove", fenced)

    def test_reset_delegates_branch_pruning(self):
        for entry_point in RESET_ENTRY_POINTS:
            with self.subTest(entry_point=entry_point):
                text = (ROOT / entry_point).read_text()
                self.assertIn("run its 5d block", text)
                self.assertIsNone(
                    re.search(r"branch\s+(-[dD]\b|--delete)|`-[dD]`|update-ref", text),
                )


if __name__ == "__main__":
    unittest.main()
