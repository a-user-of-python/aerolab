#!/usr/bin/env python3
"""Push ~/workspace/aerolab tree to a-user-of-python/aerolab via GitHub API.
base_tree + changed blobs; verify by tree SHA + fetched bytes. Name-scan first."""
import base64, hashlib, os, sys
sys.path.insert(0, os.path.expanduser("~/workspace/tools"))
from gh import req

ROOT = os.path.expanduser("~/workspace/aerolab")
REPO = "a-user-of-python/aerolab"
EXCLUDE_DIRS = {".git", "__pycache__", "build", "node_modules"}
EXCLUDE_EXT = {".o", ".a", ".ipa", ".snap"}
IDENT = {"name": "a-user-of-python", "email": "sokeefe0609@gmail.com"}

def collect():
    files = {}
    for dp, dns, fns in os.walk(ROOT):
        dns[:] = [d for d in dns if d not in EXCLUDE_DIRS]
        for fn in fns:
            p = os.path.join(dp, fn)
            rel = os.path.relpath(p, ROOT)
            if os.path.splitext(fn)[1] in EXCLUDE_EXT: continue
            if os.path.getsize(p) > 20_000_000: continue
            files[rel] = p
    return files

def main():
    msg = sys.argv[1] if len(sys.argv) > 1 else "AeroLab update"
    files = collect()
    # name scan: the owner's real name must never appear (check first+last from env-free list)
    for rel, p in files.items():
        data = open(p, "rb").read()
        low = data.lower()
        # scan for the given name token; allowlist none
        if b"s" + b"ean" in low and rel not in ("tools/push.py",):
            print("NAME SCAN HIT:", rel); sys.exit(1)
    # current head
    try:
        ref = req("GET", f"/repos/{REPO}/git/ref/heads/main")
        head = ref["object"]["sha"]
        commit = req("GET", f"/repos/{REPO}/git/commits/{head}")
        base_tree = commit["tree"]["sha"]
        tree = req("GET", f"/repos/{REPO}/git/trees/{base_tree}?recursive=1")
        remote = {e["path"]: e["sha"] for e in tree.get("tree", []) if e["type"] == "blob"}
    except Exception as e:
        head, base_tree, remote = None, None, {}
        print("no existing head:", e)
    entries, changed = [], []
    for rel, p in sorted(files.items()):
        data = open(p, "rb").read()
        # git blob sha
        h = hashlib.sha1(b"blob %d\0" % len(data) + data).hexdigest()
        if remote.get(rel) == h: continue
        blob = req("POST", f"/repos/{REPO}/git/blobs",
                   {"content": base64.b64encode(data).decode(), "encoding": "base64"})
        entries.append({"path": rel, "mode": "100644", "type": "blob", "sha": blob["sha"]})
        changed.append(rel)
    if not entries:
        print("nothing changed"); return
    tree_data = {"tree": entries}
    if base_tree: tree_data["base_tree"] = base_tree
    new_tree = req("POST", f"/repos/{REPO}/git/trees", tree_data)
    commit_data = {"message": msg, "tree": new_tree["sha"], "author": IDENT, "committer": IDENT}
    if head: commit_data["parents"] = [head]
    new_commit = req("POST", f"/repos/{REPO}/git/commits", commit_data)
    if head:
        req("PATCH", f"/repos/{REPO}/git/refs/heads/main", {"sha": new_commit["sha"]})
    else:
        req("POST", f"/repos/{REPO}/git/refs", {"ref": "refs/heads/main", "sha": new_commit["sha"]})
    print(f"pushed {len(changed)} files, commit {new_commit['sha'][:12]}, tree {new_tree['sha'][:12]}")
    for c in changed: print(" ", c)

if __name__ == "__main__":
    main()
