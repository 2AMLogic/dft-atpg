"""Tests for the branch deletion step of /repo:branches --prune."""

import pathlib
import subprocess
import tempfile
import unittest

SCRIPT = (
    pathlib.Path(__file__).resolve().parent.parent
    / ".claude/skills/repo/scripts/prune-branch.sh"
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

    def git(self, *args, cwd=None):
        return subprocess.run(
            ["git", "-c", "user.name=t", "-c", "user.email=t@example.invalid",
             "-c", "commit.gpgsign=false", *args],
            cwd=cwd or self.repo, check=True, capture_output=True, text=True,
        ).stdout.strip()

    def commit(self, message):
        self.git("commit", "-q", "--allow-empty", "-m", message)
        return self.git("rev-parse", "HEAD")

    def prune(self, flag="-D"):
        return subprocess.run(
            ["bash", str(SCRIPT), "topic", self.reviewed, flag],
            cwd=self.repo, capture_output=True, text=True,
        )

    def tip(self):
        return self.git("for-each-ref", "--format=%(objectname)", "refs/heads/topic")

    def assert_kept(self, result, expected):
        self.assertEqual(result.returncode, 1, result.stderr)
        self.assertIn("KEEP topic", result.stderr)
        self.assertEqual(self.tip(), expected)

    def test_deletes_reviewed_tip(self):
        result = self.prune()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(self.tip(), "")

    def test_keeps_branch_advanced_after_confirmation(self):
        self.git("switch", "-q", "topic")
        newer = self.commit("unreviewed")
        self.git("switch", "-q", "main")
        self.assert_kept(self.prune(), newer)

    def test_keeps_branch_checked_out_in_worktree(self):
        self.git("worktree", "add", "-q", str(self.tmp / "wt"), "topic")
        self.assert_kept(self.prune(), self.reviewed)

    def test_keeps_branch_being_bisected(self):
        self.git("switch", "-q", "topic")
        self.git("bisect", "start")
        self.git("switch", "-q", "--detach", "main")
        self.assert_kept(self.prune(), self.reviewed)

    def test_safe_delete_keeps_unmerged_branch(self):
        self.assert_kept(self.prune("-d"), self.reviewed)

    def test_safe_delete_removes_merged_branch(self):
        self.git("merge", "-q", "--ff-only", "topic")
        result = self.prune("-d")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(self.tip(), "")


if __name__ == "__main__":
    unittest.main()
