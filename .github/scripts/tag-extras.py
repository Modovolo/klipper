"""Archive distinct maintained extra versions found at fork branch tips."""
import os
import subprocess
import sys
from pathlib import Path


def git(*args):
    return subprocess.check_output(["git", *args], text=True).rstrip("\n")


def archive(upstream):
    manifest = Path(__file__).resolve().parents[1] / "modovolo-extras.txt"
    owned = {s for s in manifest.read_text().splitlines() if s and not s.startswith("#")}
    prefix = "klippy/extras/"
    pending = set()
    report = []
    branches = git("for-each-ref", "--format=%(refname)", "refs/remotes/origin").splitlines()
    for ref in branches:
        if ref.endswith("/HEAD") or ref.startswith("refs/remotes/origin/promotion/"):
            continue
        base = git("merge-base", upstream, ref)
        # Use the common ancestor, not today's upstream file list: upstream
        # itself may have added or removed a file since the fork diverged.
        added = git("diff", "--no-renames", "--diff-filter=A", "--name-only",
                    base, ref, "--", prefix).splitlines()
        tracked = git("ls-tree", "-r", "--name-only", ref, "--", prefix).splitlines()
        maintained = {path for path in tracked if path.removeprefix(prefix) in owned}
        for path in sorted(maintained.union(added)):
            name = path.removeprefix(prefix)
            if not name.endswith(".py"):
                continue
            if name not in owned:
                report.append(f"{ref}: unclassified (not tagged): {path}")
                continue
            blob = git("rev-parse", f"{ref}:{path}")
            tag = f"refs/tags/extra/{name[:-3]}/{blob}"
            if subprocess.run(["git", "show-ref", "--verify", "--quiet", tag]).returncode:
                commit = git("log", "-1", "--format=%H", ref, "--", path)
                git("update-ref", tag, commit, "0" * 40)
                pending.add(tag)
            if git("rev-parse", f"{tag}:{path}") != blob:
                raise RuntimeError(f"Tag does not contain expected module: {tag}")
            report.append(f"{ref}: {tag.removeprefix('refs/tags/')}")
    if pending:
        git("push", "--atomic", "origin", *sorted(pending))
    with open(os.environ["GITHUB_STEP_SUMMARY"], "a") as summary:
        print(f"Published {len(pending)} new module tags.\n", file=summary)
        for line in report:
            print(f"- `{line}`", file=summary)


if __name__ == "__main__":
    archive(sys.argv[1])
