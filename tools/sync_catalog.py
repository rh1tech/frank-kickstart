#!/usr/bin/env python3
#
# frank-kickstart - the SD card's firmware list, from the FRANK firmware hub
# (https://github.com/rh1tech/frank-firmware).
#
#   tools/sync_catalog.py [--dry-run]
#       sdcard/kickstart/*.xml and *.bmp, and the generated tables of
#       docs/FIRMWARE.md and docs/COVERS.md. release.sh does this first.
#   tools/sync_catalog.py --uf2 m2 /Volumes/CARD
#       for one card: downloads each firmware's file for that board from its
#       GitHub release into /uf2/m2, as the launcher expects it.
#
# --catalog FILE_OR_URL reads another catalogue (for tests).
#
# SPDX-License-Identifier: GPL-3.0-or-later
import argparse
import hashlib
import io
import json
import os
import re
import sys
import tempfile
import urllib.request
import zipfile
from concurrent.futures import ThreadPoolExecutor
from xml.sax.saxutils import escape

from PIL import Image

import mkcover

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
CARD = os.path.join(ROOT, "sdcard", "kickstart")
CATALOG = "https://data.frank2350.com/v2/catalog.json"
CAT_MAX = 256  # src/data/catalog.h
ID = re.compile(r"^[a-z0-9][a-z0-9-]{0,58}$")
SHA = re.compile(r"^[0-9a-f]{64}$")


def fetch(url):
    if "://" not in url:
        with open(url, "rb") as f:
            return f.read()
    if not url.startswith("https://"):
        raise ValueError(f"not an https address: {url}")
    req = urllib.request.Request(url, headers={"User-Agent": "frank-kickstart-sync"})
    with urllib.request.urlopen(req, timeout=120) as r:
        return r.read()


def entries_of(catalog):
    """[(firmware, entry)] the launcher can install, by id."""
    out = []
    for fw in catalog["firmware"].values():
        for e in fw["entries"]:
            if not ID.match(e["id"]):
                raise ValueError(f"bad entry id {e['id']!r}")
            if fw["release"] and e["launcher"]:
                out.append((fw, e))
    if len(out) > CAT_MAX:
        raise ValueError(f"{len(out)} entries, the launcher holds {CAT_MAX}")
    return sorted(out, key=lambda x: x[1]["id"])


def board_list(catalog, e):
    return [b for b in catalog["boards"]["launcher"] if b in e["launcher"]]


def xml_of(catalog, fw, e):
    rows = [("title", e["title"]), ("version", fw["release"]["version"][:31]), ("author", ", ".join(fw["authors"])),
            ("website", fw["repository"]), ("description", e["description"]), ("controls", e["controls"]),
            ("boards", " ".join(board_list(catalog, e)).lower())]
    return "<firmware>\n" + "".join(f"  <{k}>{escape(v)}</{k}>\n" for k, v in rows if v) + "</firmware>\n"


def bmp_of(png):
    """The launcher's BMP. A cover that is already small and has few enough
    colours is kept pixel for pixel; others go through mkcover."""
    im = Image.open(io.BytesIO(png)).convert("RGBA")
    clear = im.getchannel("A").getextrema()[0] < 255
    if im.width <= mkcover.W and im.height <= mkcover.H and im.getchannel("A").getcolors(256) is not None:
        hard = all(a in (0, 255) for _, a in im.getchannel("A").getcolors(256))
        flat = Image.new("RGB", im.size, mkcover.KEY)
        flat.paste(im.convert("RGB"), mask=im.getchannel("A"))
        colours = flat.getcolors(129)
        if hard and colours:
            pal = [c for _, c in sorted(colours, key=lambda x: (-x[0], x[1]))]
            index = {c: i for i, c in enumerate(pal)}
            out = Image.new("P", im.size)
            out.putpalette([v for c in pal for v in c])
            px = flat.tobytes()
            out.putdata([index[px[i], px[i + 1], px[i + 2]] for i in range(0, len(px), 3)])
            buf = io.BytesIO()
            out.save(buf, "BMP")
            return buf.getvalue()
    with tempfile.TemporaryDirectory() as d:
        src, dst = os.path.join(d, "in.png"), os.path.join(d, "out.bmp")
        im.save(src)
        mkcover.main(["cutout" if clear else "image", src, dst])
        with open(dst, "rb") as f:
            return f.read()


def same_picture(a, b):
    if a == b:
        return True
    x, y = (Image.open(io.BytesIO(v)).convert("RGB") for v in (a, b))
    return x.size == y.size and x.tobytes() == y.tobytes()


def table(path, lines, dry):
    """The part of a document between the generated markers."""
    begin, end = "<!-- hub:begin (tools/sync_catalog.py) -->", "<!-- hub:end -->"
    with open(path, encoding="utf-8") as f:
        s = f.read()
    if s.count(begin) != 1 or s.count(end) != 1:
        raise ValueError(f"{path}: the hub:begin / hub:end markers are missing")
    head, rest = s.split(begin)
    new = head + begin + "\n" + "\n".join(lines) + "\n" + end + rest.split(end)[1]
    if new != s and not dry:
        with open(path, "w", encoding="utf-8") as f:
            f.write(new)


def cell(s):
    return " ".join(str(s or "").split()).replace("|", "\\|")


def version_in(xml):
    m = re.search(r"<version>(.*?)</version>", xml)
    return m[1] if m else "?"


def sync(catalog, dry):
    todo = entries_of(catalog)
    if not todo:
        raise ValueError("the catalogue has nothing for the launcher")
    with ThreadPoolExecutor(8) as pool:
        art = list(pool.map(lambda x: fetch(x[1]["cover"]) if x[1]["cover"] else None, todo))
    files = {}
    for (fw, e), png in zip(todo, art):
        files[e["id"] + ".xml"] = xml_of(catalog, fw, e).encode()
        if png:
            files[e["id"] + ".bmp"] = bmp_of(png)
    have = {n for n in os.listdir(CARD) if n.endswith((".xml", ".bmp"))}
    read = {n: open(os.path.join(CARD, n), "rb").read() for n in have}
    ids = {e["id"] for _, e in todo}
    for n in sorted(files):
        base, ext = n[:-4], n[-4:]
        if n not in have:
            if ext == ".xml":
                print(f"  added    {base} {version_in(files[n].decode())}")
        elif ext == ".xml" and files[n] != read[n]:
            old, new = version_in(read[n].decode()), version_in(files[n].decode())
            print(f"  updated  {base} " + (f"{old} -> {new}" if old != new else "(texts or boards)"))
        elif ext == ".bmp" and not same_picture(files[n], read[n]):
            print(f"  cover    {base}")
    # what the hub knows but has no file for goes; what it does not know stays
    known = {e["id"]: fw for fw in catalog["firmware"].values() for e in fw["entries"]}
    gone = sorted(n for n in have if n[:-4] not in ids and n[:-4] in known)
    kept = sorted(n[:-4] for n in have if n[:-4] not in known and n.endswith(".xml"))
    for n in gone:
        if n.endswith(".xml"):
            fw = known[n[:-4]]
            why = f"{fw['release']['version']} has no file for the launcher" if fw["release"] else "no release"
            print(f"  removed  {n[:-4]} {version_in(read[n].decode())}: {why}")
    if kept:
        print("  kept, not in the hub: " + " ".join(kept))
    if not dry:
        for n, data in files.items():
            if n in read and (read[n] == data or (n.endswith(".bmp") and same_picture(read[n], data))):
                continue
            with open(os.path.join(CARD, n), "wb") as f:
                f.write(data)
        for n in gone:
            os.remove(os.path.join(CARD, n))
    rows = ["| SD entry | Firmware | Version | Boards | File for M2 (or the first board) |", "|---|---|---|---|---|"]
    credits = ["| Entry | Picture | Author | Licence | Notes |", "|---|---|---|---|---|"]
    for fw, e in todo:
        boards = board_list(catalog, e)
        name = e["launcher"].get("M2") or e["launcher"][boards[0]]
        rows.append(f"| `{e['id']}` | [{cell(fw['repository'].split('/', 3)[3])}]({fw['repository']}) | "
                    f"[{cell(fw['release']['version'])}]({fw['release']['html_url']}) | {' '.join(boards)} | `{cell(name)}` |")
        c = e["coverCredit"]
        if c:
            credits.append(f"| {e['id']} | " + " | ".join(cell(c.get(k)) for k in ("source", "author", "licence", "notes")) + " |")
    table(os.path.join(ROOT, "docs", "FIRMWARE.md"), rows, dry)
    table(os.path.join(ROOT, "docs", "COVERS.md"), credits, dry)
    print(f"{len(todo)} entries from the hub of {catalog['generated'][:16]}")


def fill_card(catalog, board, card):
    board = board.upper()
    if board not in catalog["boards"]["launcher"]:
        raise ValueError(f"the launcher does not run on {board}")
    if not os.path.isdir(card):
        raise ValueError(f"{card} is not there")
    to = os.path.join(card, "uf2", board.lower())
    os.makedirs(to, exist_ok=True)

    def one(item):
        fw, e = item
        name = e["launcher"].get(board)
        if not name:
            return None
        f = next(x for x in fw["release"]["files"] if x["name"] == name)
        dst = os.path.join(to, e["id"] + ".uf2")
        if f["sha256"] and SHA.match(f["sha256"]) and os.path.exists(dst):
            with open(dst, "rb") as h:
                if hashlib.sha256(h.read()).hexdigest() == f["sha256"]:
                    return f"  same     {e['id']}"
        data = fetch(f["url"])
        if f.get("zip"):
            z = zipfile.ZipFile(io.BytesIO(data))
            data = z.read(next(n for n in z.namelist() if os.path.basename(n) == name))
        if f["sha256"] and hashlib.sha256(data).hexdigest() != f["sha256"]:
            raise ValueError(f"{name}: arrived damaged")
        with open(dst + ".part", "wb") as h:
            h.write(data)
        os.replace(dst + ".part", dst)
        return f"  copied   {e['id']} {fw['release']['version']}"

    with ThreadPoolExecutor(4) as pool:
        for line in pool.map(one, entries_of(catalog)):
            if line:
                print(line)


def main():
    ap = argparse.ArgumentParser(description="the SD card's firmware list, from the FRANK firmware hub")
    ap.add_argument("--catalog", default=CATALOG)
    ap.add_argument("--dry-run", action="store_true", help="only say what would change")
    ap.add_argument("--uf2", nargs=2, metavar=("BOARD", "CARD"), help="download the UF2s for a board onto a card")
    a = ap.parse_args()
    try:
        catalog = json.loads(fetch(a.catalog))
        if catalog.get("version") != 2:
            raise ValueError("not a version 2 catalogue")
        if a.uf2:
            fill_card(catalog, *a.uf2)
        else:
            sync(catalog, a.dry_run)
    except (OSError, ValueError, KeyError, StopIteration, zipfile.BadZipFile) as e:
        sys.exit(f"sync_catalog: {e or type(e).__name__}")


if __name__ == "__main__":
    main()
