#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
verify_contract.py — 確認 vendored contract 沒有偷偷漂掉

兩層檢查：

  1. 本地完整性：vendor/ 下每個檔案的 SHA-256 必須符合 MANIFEST.sha256。
  2. 上游一致性（--remote，需要網路）：同一批檔案必須與 pinned commit
     在 GitHub 上的內容逐位元組相同。

任一不符就以非零退出。契約漂移必須是**吵鬧的失敗**，不是靜默的行為改變。
"""

from __future__ import annotations

import argparse
import hashlib
import sys
import urllib.request
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent
VENDOR = REPO_ROOT / "vendor"
MANIFEST = VENDOR / "MANIFEST.sha256"

PINNED_SHA = "acdbcb67a80a7cb1fdf6ba9a0a8268abd60a0b5d"
RAW_BASE = "https://raw.githubusercontent.com/ericchen2023/go-by-myself-website/%s/" % PINNED_SHA

# vendor 內的相對路徑 → 網站 repo 內的相對路徑
UPSTREAM_PATHS = {
    "gateway/python_agent/contract.py": "gateway/python_agent/contract.py",
}


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def read_manifest() -> dict:
    entries = {}
    for line in MANIFEST.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if not line:
            continue
        digest, _, name = line.partition("  ")
        entries[name] = digest
    return entries


def check_local() -> list:
    problems = []
    expected = read_manifest()
    for name, digest in sorted(expected.items()):
        path = VENDOR / name
        if not path.exists():
            problems.append("MISSING  %s" % name)
            continue
        actual = sha256_file(path)
        if actual != digest:
            problems.append("MODIFIED %s\n           expected %s\n           actual   %s"
                            % (name, digest, actual))
    # __pycache__/*.pyc 是 import 產生的建置產物，不是 vendored 內容
    present = {str(p.relative_to(VENDOR)) for p in VENDOR.rglob("*")
               if p.is_file() and p.name != MANIFEST.name
               and "__pycache__" not in p.parts and p.suffix != ".pyc"}
    for extra in sorted(present - set(expected)):
        problems.append("UNTRACKED %s (not in MANIFEST.sha256)" % extra)
    return problems


def check_remote() -> list:
    problems = []
    for local_name, upstream_name in sorted(UPSTREAM_PATHS.items()):
        local_path = VENDOR / local_name
        if not local_path.exists():
            problems.append("MISSING  %s" % local_name)
            continue
        try:
            with urllib.request.urlopen(RAW_BASE + upstream_name, timeout=20) as response:
                upstream = response.read()
        except Exception as error:
            problems.append("UNREACHABLE %s (%s)" % (upstream_name, type(error).__name__))
            continue
        if hashlib.sha256(upstream).hexdigest() != sha256_file(local_path):
            problems.append("DRIFTED  %s differs from pinned commit %s"
                            % (local_name, PINNED_SHA[:12]))
    # contracts/ 也逐一比對
    for path in sorted((VENDOR / "contracts").glob("*.json")):
        upstream_name = "contracts/" + path.name
        try:
            with urllib.request.urlopen(RAW_BASE + upstream_name, timeout=20) as response:
                upstream = response.read()
        except Exception as error:
            problems.append("UNREACHABLE %s (%s)" % (upstream_name, type(error).__name__))
            continue
        if hashlib.sha256(upstream).hexdigest() != sha256_file(path):
            problems.append("DRIFTED  contracts/%s differs from pinned commit %s"
                            % (path.name, PINNED_SHA[:12]))
    return problems


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument("--remote", action="store_true",
                        help="另外比對 GitHub 上 pinned commit 的內容（需要網路）")
    arguments = parser.parse_args()

    problems = check_local()
    scope = "local"
    if arguments.remote:
        problems += check_remote()
        scope = "local + upstream"

    if problems:
        sys.stderr.write("Contract verification FAILED (%s):\n" % scope)
        for problem in problems:
            sys.stderr.write("  %s\n" % problem)
        return 1

    count = len(read_manifest())
    sys.stdout.write("Contract verified (%s): %d vendored files match pinned commit %s.\n"
                     % (scope, count, PINNED_SHA[:12]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
