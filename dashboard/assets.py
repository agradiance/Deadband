"""
Page assets (CSS/JS) for working offline on the robot's WiFi.

FastHTML and MonsterUI normally load htmx, FrankenUI, Tailwind, ApexCharts, ...
from online CDNs. On the robot's 'myAP' WiFi there is no internet, so
fetch_assets.py downloads those files once (while you are online) into
dashboard/static/ and records them in static/assets.json. main.py then rewrites
the page headers to use the local copies.

This works from whatever URLs the installed FastHTML/MonsterUI versions use, so
it does not depend on their internal file layout.
"""

import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
STATIC_DIR = HERE / "static"
MAPPING_FILE = STATIC_DIR / "assets.json"

THEME_OPTIONS = dict(apex_charts=True, daisy=True)


def theme_headers():
    from monsterui.all import Theme
    return list(Theme.blue.headers(**THEME_OPTIONS))


def fasthtml_default_scripts():
    """The CDN scripts FastHTML adds by default (htmx, fasthtml.js, ...)."""
    import fasthtml.core as core
    found = []
    for value in vars(core).values():
        tag = getattr(value, "tag", None)
        attrs = getattr(value, "attrs", None)
        if tag == "script" and isinstance(attrs, dict):
            src = attrs.get("src", "")
            if isinstance(src, str) and src.startswith("http") and \
                    any(k in src for k in ("htmx", "fasthtml-js", "surreal", "css-scope-inline")):
                if all(getattr(f, "attrs", {}).get("src") != src for f in found):
                    found.append(value)
    if not any("htmx" in f.attrs.get("src", "") for f in found):
        from fasthtml.common import Script
        found.insert(0, Script(src="https://cdn.jsdelivr.net/npm/htmx.org@2.0.4/dist/htmx.min.js"))
    return found


def _walk(items):
    for it in items:
        if isinstance(it, (list, tuple)):
            yield from _walk(it)
        elif hasattr(it, "attrs"):
            yield it


def collect_urls(headers):
    """(url, kind) for every external script/stylesheet in the headers."""
    out = []
    for ft in _walk(headers):
        for key in ("src", "href"):
            url = ft.attrs.get(key)
            if isinstance(url, str) and url.startswith("http"):
                kind = "js" if ft.tag == "script" else "css"
                if ft.tag == "link" and "stylesheet" not in str(ft.attrs.get("rel", "")):
                    continue   # preconnect/font hints etc.
                out.append((url, kind))
    return out


def load_mapping():
    try:
        return json.loads(MAPPING_FILE.read_text())
    except (OSError, ValueError):
        return {}


def localize(headers, mapping):
    """Rewrites src/href of downloaded assets to the local /static/ copies.
    Returns (headers, list_of_urls_still_online)."""
    missing = []
    for ft in _walk(headers):
        for key in ("src", "href"):
            url = ft.attrs.get(key)
            if isinstance(url, str) and url.startswith("http"):
                if url in mapping and (STATIC_DIR / Path(mapping[url]).name).exists():
                    ft.attrs[key] = mapping[url]
                elif ft.tag == "script" or "stylesheet" in str(ft.attrs.get("rel", "")):
                    missing.append(url)
    return headers, missing
