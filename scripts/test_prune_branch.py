"""Exercise the published branch-prune steps in disposable repositories."""

import pathlib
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

    def test_both_entry_points_are_pinned(self):
        pins = {
            line.partition("#")[0].strip()
            for line in (ROOT / ".repo/resync-ignore").read_text().splitlines()
        }
        for entry_point in ENTRY_POINTS:
            self.assertIn(entry_point, pins)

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


if __name__ == "__main__":
    unittest.main()
