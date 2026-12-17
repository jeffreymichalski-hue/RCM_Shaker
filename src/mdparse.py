"""A small markdown parser for the help system: headings, paragraphs, lists, tables, code, quotes, rules, images and links.

It turns text into blocks (tuples) and inline spans, which the help window draws into a Tk Text widget and the search
index flattens to plain text. No Tk here, so it is tested headless.

Blocks:
    ("h", level, spans)            a heading (1-6)
    ("p", spans)                   a paragraph
    ("li", ordered, number, depth, spans)    one list item (depth 0 is the top level)
    ("code", text)                 a fenced code block
    ("table", header, rows)        header: [spans per cell]; rows: [[spans per cell]]
    ("quote", spans)               a block quote
    ("hr",)                        a horizontal rule
    ("img", alt, src)              an image on a line of its own

A span is (text, styles) where styles is a frozenset of: "b", "i", "code", "link:<target>", "img:<src>".
"""
import re
from typing import List, Tuple

Span = Tuple[str, frozenset]

_INLINE = re.compile(
    r"(?P<code>`(?P<c>[^`]+)`)"
    r"|(?P<img>!\[(?P<ialt>[^\]]*)\]\((?P<isrc>[^)\s]+)\))"
    r"|(?P<link>\[(?P<ltxt>[^\]]+)\]\((?P<lurl>[^)\s]+)\))"
    r"|(?P<bold>\*\*(?P<b>.+?)\*\*)"
    r"|(?P<ital>(?<![\*\w])\*(?P<i>[^\s*][^*]*?)\*(?![\*\w]))"
)
_FENCE = re.compile(r"^\s*(```|~~~)\s*(\w*)\s*$")
_HEADING = re.compile(r"^(#{1,6})\s+(.*?)\s*#*\s*$")
_HR = re.compile(r"^\s*(?:-{3,}|\*{3,}|_{3,})\s*$")
_ITEM = re.compile(r"^(\s*)([-*+]|\d+[.)])\s+(.*)$")
_TABLE_SEP = re.compile(r"^\s*\|?\s*:?-+:?\s*(?:\|\s*:?-+:?\s*)*\|?\s*$")
_IMG_LINE = re.compile(r"^\s*!\[(?P<alt>[^\]]*)\]\((?P<src>[^)\s]+)\)\s*$")


def parse_inline(text: str, styles: frozenset = frozenset()) -> List[Span]:
    """Split a line of markdown into styled spans. Bold, italic and links nest; code does not."""
    spans: List[Span] = []
    pos = 0
    for m in _INLINE.finditer(text):
        if m.start() > pos:
            spans.append((text[pos:m.start()], styles))
        if m.group("code"):
            spans.append((m.group("c"), styles | {"code"}))
        elif m.group("img"):
            spans.append(("[image: %s]" % (m.group("ialt") or m.group("isrc")), styles | {"img:" + m.group("isrc")}))
        elif m.group("link"):
            spans.extend(parse_inline(m.group("ltxt"), styles | {"link:" + m.group("lurl")}))
        elif m.group("bold"):
            spans.extend(parse_inline(m.group("b"), styles | {"b"}))
        else:
            spans.extend(parse_inline(m.group("i"), styles | {"i"}))
        pos = m.end()
    if pos < len(text):
        spans.append((text[pos:], styles))
    return [s for s in spans if s[0]]


def plain(spans: List[Span]) -> str:
    return "".join(t for t, _ in spans)


def _cells(line: str) -> List[str]:
    line = line.strip()
    if line.startswith("|"):
        line = line[1:]
    if line.endswith("|") and not line.endswith("\\|"):
        line = line[:-1]
    return [c.strip().replace("\\|", "|") for c in re.split(r"(?<!\\)\|", line)]


def _starts_block(line: str) -> bool:
    return bool(_FENCE.match(line) or _HEADING.match(line) or _HR.match(line) or _ITEM.match(line) or line.lstrip().startswith(">")
                or _IMG_LINE.match(line))


def parse(text: str) -> list:
    """Markdown text -> a list of blocks (see the module docstring)."""
    lines = text.replace("\r\n", "\n").replace("\t", "    ").split("\n")
    blocks: list = []
    i, n = 0, len(lines)
    while i < n:
        line = lines[i]
        if not line.strip():
            i += 1
            continue
        m = _FENCE.match(line)
        if m:
            fence, buf = m.group(1), []
            i += 1
            while i < n and not lines[i].strip().startswith(fence):
                buf.append(lines[i])
                i += 1
            i += 1                                                          # the closing fence
            blocks.append(("code", "\n".join(buf)))
            continue
        m = _HEADING.match(line)
        if m:
            blocks.append(("h", len(m.group(1)), parse_inline(m.group(2))))
            i += 1
            continue
        if _HR.match(line):
            blocks.append(("hr",))
            i += 1
            continue
        m = _IMG_LINE.match(line)
        if m:
            blocks.append(("img", m.group("alt"), m.group("src")))
            i += 1
            continue
        if "|" in line and i + 1 < n and _TABLE_SEP.match(lines[i + 1]):
            header = [parse_inline(c) for c in _cells(line)]
            rows = []
            i += 2
            while i < n and lines[i].strip() and "|" in lines[i]:
                rows.append([parse_inline(c) for c in _cells(lines[i])])
                i += 1
            blocks.append(("table", header, rows))
            continue
        if line.lstrip().startswith(">"):
            buf = []
            while i < n and lines[i].lstrip().startswith(">"):
                buf.append(lines[i].lstrip()[1:].strip())
                i += 1
            blocks.append(("quote", parse_inline(" ".join(buf))))
            continue
        m = _ITEM.match(line)
        if m:
            indent_levels: List[int] = []
            while i < n:
                m = _ITEM.match(lines[i])
                if m:
                    ind = len(m.group(1).replace("\t", "    "))
                    while indent_levels and ind < indent_levels[-1]:
                        indent_levels.pop()
                    if not indent_levels or ind > indent_levels[-1]:
                        indent_levels.append(ind)
                    marker, body = m.group(2), m.group(3)
                    ordered = marker[0].isdigit()
                    number = int(marker[:-1]) if ordered else None
                    blocks.append(["li", ordered, number, len(indent_levels) - 1, body])
                    i += 1
                elif lines[i].strip() and lines[i].startswith(" ") and blocks and blocks[-1][0] == "li" and not _starts_block(lines[i]):
                    blocks[-1][4] += " " + lines[i].strip()                  # a wrapped item
                    i += 1
                elif not lines[i].strip() and i + 1 < n and _ITEM.match(lines[i + 1]):
                    i += 1                                                  # a blank line inside a list
                else:
                    break
            for k, b in enumerate(blocks):
                if isinstance(b, list) and b[0] == "li":
                    blocks[k] = ("li", b[1], b[2], b[3], parse_inline(b[4]))
            continue
        buf = [line.strip()]
        i += 1
        while i < n and lines[i].strip() and not _starts_block(lines[i]) and not ("|" in lines[i] and i + 1 < n and _TABLE_SEP.match(lines[i + 1])):
            buf.append(lines[i].strip())
            i += 1
        blocks.append(("p", parse_inline(" ".join(buf))))
    return blocks


def block_text(b) -> str:
    """The plain text of one block (for the search index)."""
    k = b[0]
    if k in ("h", "p", "quote"):
        return plain(b[2] if k == "h" else b[1])
    if k == "li":
        return plain(b[4])
    if k == "code":
        return b[1]
    if k == "table":
        return " ".join(plain(c) for c in b[1]) + " " + " ".join(plain(c) for row in b[2] for c in row)
    if k == "img":
        return b[1]
    return ""


def blocks_text(blocks) -> str:
    return "\n".join(t for t in (block_text(b) for b in blocks) if t)
