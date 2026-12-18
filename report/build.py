"""
Builds the ECE 5730 final report: report.md -> <NETIDS>/index.html (+ images),
checks it against the submission rules, and zips it.

    python build.py            build, check, zip
    python build.py --open     same, then serve it on localhost and open it (the
                               YouTube embed fails with error 153 from file://)

Needs pandoc (https://pandoc.org/installing.html) on PATH or in its default
install folder. Everything else is the Python standard library.

Source conventions:
  - images go in images/, named with letters, digits and underscores only
  - a line  !include ../scanner_display/scanner.c  becomes a code listing
  - YouTube videos are embedded with a raw <iframe> (no video files allowed)
"""

import functools
import html.parser
import http.server
import os
import re
import shutil
import subprocess
import sys
import webbrowser
import zipfile
from pathlib import Path

NETIDS = "deg273_ar2346_pb587"   # concatenated netids of all group members

HERE = Path(__file__).resolve().parent
SRC = HERE / "report.md"
HEAD = HERE / "head.html"
IMAGES = HERE / "images"
OUT_ROOT = HERE / "out"
OUT = OUT_ROOT / NETIDS

NAME_OK = re.compile(r"^[A-Za-z0-9_]+(\.[A-Za-z0-9]+)?$")
VIDEO_EXT = {".mp4", ".mov", ".avi", ".mkv", ".webm", ".m4v", ".wmv", ".gif"}
MAX_IMAGE_BYTES = 1_000_000
LANG = {".c": "c", ".h": "c", ".py": "python", ".pio": "asm", ".txt": "cmake", ".cmake": "cmake"}


def find_pandoc():
    p = shutil.which("pandoc")
    if p:
        return p
    for base in (os.environ.get("LOCALAPPDATA", ""), os.environ.get("ProgramFiles", "")):
        cand = Path(base) / "Pandoc" / "pandoc.exe"
        if cand.exists():
            return str(cand)
    sys.exit("pandoc not found: install it from https://pandoc.org/installing.html")


def expand_includes(text):
    def listing(m):
        path = (HERE / m.group(1).strip()).resolve()
        if not path.exists():
            sys.exit(f"!include: {path} not found")
        lang = LANG.get(path.suffix.lower(), "")
        if path.name == "CMakeLists.txt":
            lang = "cmake"
        body = path.read_text(encoding="utf-8", errors="replace").rstrip()
        fence = "~~~~~~~~"
        return f"{fence} {{.{lang} .numberLines}}\n{body}\n{fence}" if lang else f"{fence}\n{body}\n{fence}"
    return re.sub(r"^!include\s+(.+)$", listing, text, flags=re.M)


class Links(html.parser.HTMLParser):
    def __init__(self):
        super().__init__()
        self.refs = []

    def handle_starttag(self, tag, attrs):
        for k, v in attrs:
            if k in ("src", "href") and v:
                self.refs.append((tag, v))


def check(out_dir):
    errors, warnings = [], []
    for p in out_dir.rglob("*"):
        rel = p.relative_to(out_dir)
        for part in rel.parts:
            if part.startswith("."):
                errors.append(f"hidden file/dir: {rel}")
            elif not NAME_OK.match(part):
                errors.append(f"bad name (letters, digits, underscores only): {rel}")
        if p.is_file():
            if p.suffix.lower() in VIDEO_EXT:
                errors.append(f"video file not allowed, embed from YouTube: {rel}")
            if p.suffix.lower() in {".png", ".jpg", ".jpeg"} and p.stat().st_size > MAX_IMAGE_BYTES:
                warnings.append(f"large image ({p.stat().st_size // 1024} KB), consider shrinking: {rel}")

    parser = Links()
    parser.feed((out_dir / "index.html").read_text(encoding="utf-8"))
    for tag, ref in parser.refs:
        if re.match(r"^(https?:|mailto:|#|data:)", ref):
            continue
        if re.match(r"^(file:|/|[A-Za-z]:\\)", ref):
            errors.append(f"absolute link, must be relative: {ref}")
            continue
        target = ref.split("#")[0].split("?")[0]
        if not target:
            continue
        # exact-case check: walk each path part so Windows' case-insensitivity can't hide a mismatch
        cur = out_dir
        for part in Path(target).parts:
            names = {c.name for c in cur.iterdir()} if cur.is_dir() else set()
            if part not in names:
                errors.append(f"broken or wrong-case link in <{tag}>: {ref}")
                break
            cur = cur / part

    text = (out_dir / "index.html").read_text(encoding="utf-8")
    for tag in sorted(set(re.findall(r"&lt;(img|iframe|figure|video)\b", text))):
        errors.append(f"<{tag}> rendered as text: raw HTML lines must not be indented 4+ spaces")
    todos = len(re.findall(r"\bTODO\b", text))
    if todos:
        warnings.append(f"{todos} TODO(s) left in the report")
    return errors, warnings


def main():
    pandoc = find_pandoc()
    if OUT_ROOT.exists():
        shutil.rmtree(OUT_ROOT)
    OUT.mkdir(parents=True)

    md = expand_includes(SRC.read_text(encoding="utf-8"))
    tmp = HERE / "_expanded.md"
    tmp.write_text(md, encoding="utf-8")
    args = [pandoc, str(tmp),
            "--from", "markdown+raw_html",
            "--standalone", "--toc", "--toc-depth=2", "--number-sections",
            "--include-in-header", str(HEAD),
            "--resource-path", str(HERE),
            "--output", str(OUT / "index.html")]
    try:
        r = subprocess.run(args + ["--math-method=mathml", "--syntax-highlighting=tango"],
                           capture_output=True, text=True)
        if r.returncode != 0:   # older pandoc only knows the old option names
            r = subprocess.run(args + ["--mathml", "--highlight-style=tango"],
                               capture_output=True, text=True)
        sys.stderr.write(r.stderr)
        if r.returncode != 0:
            sys.exit("pandoc failed")
    finally:
        tmp.unlink(missing_ok=True)

    if IMAGES.exists():
        used = (OUT / "index.html").read_text(encoding="utf-8")
        for img in IMAGES.iterdir():
            if img.is_file() and f"images/{img.name}" in used:
                (OUT / "images").mkdir(exist_ok=True)
                shutil.copy2(img, OUT / "images" / img.name)

    errors, warnings = check(OUT)
    for w in warnings:
        print("warning:", w)
    for e in errors:
        print("ERROR:  ", e)
    if errors:
        sys.exit(f"{len(errors)} error(s); not zipping")

    zip_path = OUT_ROOT / f"{NETIDS}.zip"
    with zipfile.ZipFile(zip_path, "w", zipfile.ZIP_DEFLATED) as z:
        for p in sorted(OUT.rglob("*")):
            z.write(p, p.relative_to(OUT_ROOT))
    print(f"built {OUT / 'index.html'}")
    print(f"zipped {zip_path} ({zip_path.stat().st_size // 1024} KB)")
    if "--open" in sys.argv:
        serve()


class QuietHandler(http.server.SimpleHTTPRequestHandler):
    def log_message(self, *args):
        pass


def serve():
    handler = functools.partial(QuietHandler, directory=str(OUT))
    try:
        server = http.server.ThreadingHTTPServer(("127.0.0.1", 8000), handler)
    except OSError:
        server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), handler)
    url = f"http://localhost:{server.server_port}/"
    print(f"serving {url}  (rebuild in another terminal and refresh; Ctrl+C to stop)", flush=True)
    webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
