"""
Download the dashboard's CSS/JS so it works on the robot's WiFi (no internet).

Run this ONCE while your laptop is on a normal internet connection, after
installing the requirements:

    python fetch_assets.py

It saves the files in dashboard/static/ and writes static/assets.json.
Run it again if you upgrade python-fasthtml or monsterui.
"""

import hashlib
import json
import sys
import urllib.request
from pathlib import Path

from assets import STATIC_DIR, MAPPING_FILE, theme_headers, fasthtml_default_scripts, collect_urls


def local_name(url: str, kind: str) -> str:
    base = url.split("?")[0].rstrip("/").split("/")[-1] or "asset"
    base = "".join(c if c.isalnum() or c in "._-" else "_" for c in base)
    if not base.endswith("." + kind):
        base += "." + kind
    return hashlib.sha1(url.encode()).hexdigest()[:8] + "_" + base


def main():
    STATIC_DIR.mkdir(exist_ok=True)
    urls = collect_urls(fasthtml_default_scripts() + theme_headers())
    mapping, failed = {}, []
    for url, kind in urls:
        name = local_name(url, kind)
        try:
            req = urllib.request.Request(url, headers={"User-Agent": "Mozilla/5.0"})
            with urllib.request.urlopen(req, timeout=30) as r:
                data = r.read()
            (STATIC_DIR / name).write_bytes(data)
            mapping[url] = "/static/" + name
            print(f"ok    {len(data):>9,} B  {url}")
        except Exception as e:
            failed.append(url)
            print(f"FAIL  {url}  ({e})")
    MAPPING_FILE.write_text(json.dumps(mapping, indent=2))
    print(f"\n{len(mapping)} files saved in {STATIC_DIR}")
    if failed:
        print(f"{len(failed)} failed - check your internet connection and run again.")
        sys.exit(1)


if __name__ == "__main__":
    main()
