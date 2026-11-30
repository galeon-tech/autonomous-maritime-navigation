#!/usr/bin/env python3
"""Fail-closed publication checks for this repository's approved identity."""
import os
import re
import subprocess
import sys
from pathlib import Path

NAME = "Galeon Engineering"
EMAIL = "admin@galeonindustries.com"
REMOTE = "https://github.com/galeon-tech/autonomous-maritime-navigation.git"


def run(*args, env=None):
    return subprocess.check_output(args, text=True, env=env).strip()


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def identity():
    for role in ("AUTHOR", "COMMITTER"):
        ident = run("git", "var", f"GIT_{role}_IDENT")
        require(ident.startswith(f"{NAME} <{EMAIL}> "), f"Unexpected {role} identity")


def message(text):
    # All email addresses and attribution lines must use the approved identity.
    for email in re.findall(r"[\w.+-]+@[\w.-]+\.[A-Za-z]{2,}", text):
        require(email == EMAIL, "Unapproved email in commit message")
    for line in text.splitlines():
        if re.match(r"(?i)^\s*(co-authored-by|signed-off-by|reviewed-by|acked-by|tested-by):", line):
            require(line.split(":", 1)[1].strip() == f"{NAME} <{EMAIL}>", "Unapproved attribution trailer")
    # Private names belong in clone-local configuration, never in public source.
    blocked = run("git", "config", "--local", "--get", "privacy.blockedPattern")
    require(bool(blocked.strip()), "Configure privacy.blockedPattern locally before committing")
    require(not re.search(blocked, text, flags=re.IGNORECASE), "Personal/work attribution in commit message")


def push(url):
    require(url == REMOTE, "Unexpected push destination")
    identity()
    env = os.environ.copy()
    for key in ("GH_TOKEN", "GITHUB_TOKEN"):
        env.pop(key, None)
    env["GH_CONFIG_DIR"] = str(Path.home() / ".config/gh-galeon")
    require(run("gh", "api", "user", "--jq", ".login", env=env) == "admin-galeon", "Unexpected GitHub account")
    for line in sys.stdin:
        local_ref, local_sha, remote_ref, remote_sha = line.split()
        if set(local_sha) == {"0"}:
            continue
        # Check all reachable history, including first pushes and tags.
        for commit in run("git", "rev-list", local_sha).splitlines():
            fields = run("git", "show", "-s", "--format=%an%n%ae%n%cn%n%ce", commit).splitlines()
            require(fields == [NAME, EMAIL, NAME, EMAIL], "Unapproved identity in outgoing history")
            message(run("git", "show", "-s", "--format=%B", commit))
            raw = run("git", "cat-file", "commit", commit)
            require("\ngpgsig " not in raw, "Signed commits require separate identity review")


if __name__ == "__main__":
    try:
        mode = sys.argv[1]
        if mode == "identity":
            identity()
        elif mode == "message":
            message(Path(sys.argv[2]).read_text())
        elif mode == "push":
            push(sys.argv[2])
        else:
            raise ValueError("Unknown check")
    except Exception as exc:
        print(f"Identity check blocked operation: {exc}", file=sys.stderr)
        sys.exit(1)
