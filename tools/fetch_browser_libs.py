#!/usr/bin/env python3
"""Extract Debian library packages into a local sysroot (no root required).
Used only to give headless Chromium its shared libraries for UI tests."""
import os, re, subprocess, sys, urllib.request, shutil

BASE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".local")
ROOT = os.path.join(BASE, "deb-cache")
SYSROOT = os.path.join(BASE, "sysroot")
os.makedirs(ROOT, exist_ok=True)
os.makedirs(SYSROOT, exist_ok=True)

pkgs_path = os.path.join(ROOT, "Packages")
if not os.path.exists(pkgs_path):
    url = "https://deb.debian.org/debian/dists/bookworm/main/binary-arm64/Packages.gz"
    subprocess.run(["curl", "-sfL", url, "-o", pkgs_path + ".gz"], check=True)
    subprocess.run(["gzip", "-df", pkgs_path + ".gz"], check=True)

text = open(pkgs_path, encoding="utf-8", errors="replace").read()
db = {}
for block in text.split("\n\n"):
    name = re.search(r"^Package: (.+)$", block, re.M)
    arch = re.search(r"^Architecture: (.+)$", block, re.M)
    fn = re.search(r"^Filename: (.+)$", block, re.M)
    dep = re.search(r"^Depends: (.+)$", block, re.M)
    prov = re.search(r"^Provides: (.+)$", block, re.M)
    if not (name and arch and fn):
        continue
    if arch.group(1) not in ("arm64", "all"):
        continue
    entry = {"file": fn.group(1), "deps": dep.group(1) if dep else ""}
    db.setdefault(name.group(1), entry)
    if prov:
        for p in prov.group(1).split(","):
            db.setdefault(p.strip().split(" ")[0], entry)

ROOTS = [
    "libnspr4", "libnss3", "libatk1.0-0", "libatk-bridge2.0-0", "libatspi2.0-0",
    "libdbus-1-3", "libxcomposite1", "libxdamage1", "libxfixes3", "libxrandr2",
    "libgbm1", "libxkbcommon0", "libasound2", "libcups2", "libdrm2",
    "libx11-xcb1", "libxcursor1", "libxi6", "libxtst6", "libsoup-3.0-0",
    "libgtk-3-0", "libpango-1.0-0", "libcairo2", "libgdk-pixbuf-2.0-0",
    "libepoxy0", "libwayland-server0", "libxcb1", "libexpat1", "libglib2.0-0",
    "libfontconfig1", "libfreetype6", "libharfbuzz0b", "libpng16-16",
    "libxrender1", "libx11-6", "libxext6", "libuuid1", "libzstd1",
    "libxkbcommon-x11-0", "fonts-dejavu-core",
]

seen = set()
queue = list(ROOTS)
resolved = []
while queue:
    n = queue.pop(0)
    if n in seen:
        continue
    seen.add(n)
    e = db.get(n)
    if not e:
        continue
    resolved.append(n)
    for alt in e["deps"].split(","):
        alt = alt.strip()
        if not alt:
            continue
        # choose first alternative that exists, preferring plain names
        candidates = [re.sub(r"\s*[\(|].*$", "", a.strip()) for a in alt.split("|")]
        for c in candidates:
            if c in db:
                if c not in seen:
                    queue.append(c)
                break

files = sorted({db[n]["file"] for n in resolved})
print(f"resolved {len(resolved)} packages, {len(files)} debs", file=sys.stderr)
for rel in files:
    dest = os.path.join(ROOT, os.path.basename(rel))
    if not os.path.exists(dest):
        subprocess.run(["curl", "-sfL", "https://deb.debian.org/debian/" + rel, "-o", dest], check=True)
    subprocess.run(["dpkg-deb", "-x", dest, SYSROOT], check=True)

print("sysroot:", SYSROOT, file=sys.stderr)
