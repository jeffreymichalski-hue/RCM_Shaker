#!/usr/bin/env bash
# Build PDFs from markdown documents the way the AxonDrive documentation PDFs are made: pandoc (markdown -> HTML), then wkhtmltopdf.
#   usage:  tools/make_pdf.sh documentation/TEST_WRITERS_MANUAL.md [more.md ...]
# The PDF is written next to its markdown file. Needs pandoc and wkhtmltopdf.
set -euo pipefail
command -v pandoc >/dev/null || { echo "pandoc is not installed" >&2; exit 1; }
command -v wkhtmltopdf >/dev/null || { echo "wkhtmltopdf is not installed" >&2; exit 1; }
[ "$#" -ge 1 ] || { echo "usage: $0 file.md [file.md ...]" >&2; exit 1; }
css="$(mktemp --suffix=.css)"; rt="$(mktemp -d)"; chmod 700 "$rt"; export XDG_RUNTIME_DIR="$rt"; trap 'rm -rf "$css" "$rt"' EXIT
cat > "$css" <<'CSS'
body { font-family: "DejaVu Sans", Arial, sans-serif; font-size: 9.6pt; line-height: 1.45; color: #1d2227; }
h1 { font-size: 21pt; margin: 0 0 6pt 0; padding-bottom: 5pt; border-bottom: 2px solid #1a5fb4; color: #14181c; }
h2 { font-size: 14.5pt; margin: 20pt 0 6pt 0; color: #1a5fb4; page-break-after: avoid; }
h3 { font-size: 11.5pt; margin: 14pt 0 4pt 0; color: #24292e; page-break-after: avoid; }
h4 { font-size: 10pt; margin: 10pt 0 3pt 0; }
p, li { margin: 4pt 0; }
em { color: #444; }
a { color: #1a5fb4; text-decoration: none; }
code { font-family: "DejaVu Sans Mono", monospace; font-size: 8.4pt; background: #f1f3f5; padding: 0 2pt; border-radius: 2pt; }
pre { background: #f6f8fa; border: 1px solid #e1e4e8; padding: 7pt 9pt; font-size: 8pt; line-height: 1.35; page-break-inside: avoid; white-space: pre-wrap; }
pre code { background: none; padding: 0; font-size: 8pt; }
table { border-collapse: collapse; width: 100%; margin: 8pt 0; font-size: 8.8pt; page-break-inside: auto; }
tr { page-break-inside: avoid; }
th { background: #eef1f5; text-align: left; font-weight: bold; }
th, td { border: 1px solid #cfd6dd; padding: 3pt 6pt; vertical-align: top; }
blockquote { border-left: 3px solid #c3ccd5; margin: 6pt 0; padding: 1pt 10pt; color: #444; }
img { max-width: 100%; border: 1px solid #d8dde3; }
hr { border: 0; border-top: 1px solid #d8dde3; }
CSS
for md in "$@"; do
  dir="$(cd "$(dirname "$md")" && pwd)"; base="$(basename "$md" .md)"
  title="$(grep -m1 '^# ' "$md" | sed 's/^# //')"; [ -n "$title" ] || title="$base"
  html="$(mktemp --suffix=.html)"
  pandoc "$md" -f gfm -t html5 --standalone --embed-resources --metadata pagetitle="$title" -c "$css" --resource-path="$dir" -o "$html"
  ( cd "$dir" && wkhtmltopdf --quiet --enable-local-file-access --page-size Letter \
      --margin-top 18mm --margin-bottom 18mm --margin-left 16mm --margin-right 16mm \
      "$html" "$dir/$base.pdf" )
  rm -f "$html"
  echo "wrote $dir/$base.pdf"
done
