"""A2 RCM Shaker's help system: the documents read into a tree of topics, with a table of contents and full-text search.

The sources are markdown files listed in help/contents.json (the new help topics under help/, and the guides under
documentation/ - read where they are, so a guide has one copy). Each file is a book; its "##" headings are chapters and its "###"
headings are sections. Deeper headings stay inside their section.

No Tk here: the index, the links and the search are tested headless (simulation/test_help.py); gui_help.py is the window.
"""
import json
import os
import re
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

from . import mdparse

MANIFEST = os.path.join("help", "contents.json")


def project_root() -> str:
    return os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def slug(text: str) -> str:
    s = re.sub(r"[^a-z0-9]+", "-", text.lower()).strip("-")
    return s or "topic"


@dataclass
class Topic:
    id: str
    title: str
    level: int                      # 0 a book, 1 a chapter (##), 2 a section (###)
    book: str
    parent: Optional[str]
    order: int
    blocks: list = field(default_factory=list)       # this topic's own blocks, without its heading
    children: List[str] = field(default_factory=list)
    text: str = ""                  # the plain text of the blocks, for search
    source: str = ""                # the file it came from


@dataclass
class Hit:
    topic: Topic
    score: int
    snippet: str
    marks: List[Tuple[int, int]]    # (start, end) of the matched words inside the snippet


class HelpIndex:
    def __init__(self):
        self.topics: Dict[str, Topic] = {}
        self.order: List[str] = []          # every topic id, in reading order (the table of contents, flattened)
        self.books: List[str] = []          # the book ids, in manifest order
        self.missing: List[str] = []        # manifest files that were not found
        self.stems: Dict[str, str] = {}     # slug of a document's file name -> its book id (for links such as [x](Other_Guide.md))

    # ------------------------------------------------------------ building
    def _add(self, t: Topic):
        self.topics[t.id] = t
        self.order.append(t.id)
        if t.parent:
            self.topics[t.parent].children.append(t.id)
        else:
            self.books.append(t.id)

    def add_book(self, text: str, book_id: str, title: Optional[str] = None, source: str = ""):
        """Read one markdown document: the first # heading is the book (or `title`), ## chapters, ### sections."""
        blocks = mdparse.parse(text)
        used: Dict[str, int] = {}

        def unique(base):
            used[base] = used.get(base, 0) + 1
            return base if used[base] == 1 else "%s-%d" % (base, used[base])

        bid = unique(book_id)
        self.stems[slug(os.path.splitext(os.path.basename(source or book_id))[0])] = bid
        head = None
        if blocks and blocks[0][0] == "h" and blocks[0][1] == 1:
            head = mdparse.plain(blocks[0][2])
            blocks = blocks[1:]
        book = Topic(bid, title or head or book_id, 0, bid, None, len(self.order), source=source)
        self._add(book)
        cur = book
        chapter = None

        def new_topic(level, name, parent):
            part = unique("%s/%s" % (parent.id, slug(name))).split("/")[-1]       # the heading's slug, numbered when it repeats
            t = Topic("%s/%s" % (parent.id, part), name, level, bid, parent.id, len(self.order), source=source)
            self._add(t)
            return t

        for b in blocks:
            if b[0] == "h" and b[1] == 2:
                chapter = cur = new_topic(1, mdparse.plain(b[2]), book)
            elif b[0] == "h" and b[1] == 3:
                parent = chapter or book
                cur = new_topic(2, mdparse.plain(b[2]), parent)
            else:
                cur.blocks.append(b)
        for tid in [t for t in self.order if self.topics[t].book == bid]:
            t = self.topics[tid]
            t.text = mdparse.blocks_text(t.blocks)

    # ------------------------------------------------------------ reading
    def topic(self, tid: str) -> Optional[Topic]:
        return self.topics.get(tid)

    def path(self, tid: str) -> List[Topic]:
        """The topic and its parents, the book first."""
        out, t = [], self.topics.get(tid)
        while t is not None:
            out.append(t)
            t = self.topics.get(t.parent) if t.parent else None
        return out[::-1]

    def breadcrumb(self, tid: str) -> str:
        return "  >  ".join(t.title for t in self.path(tid))

    def section_blocks(self, tid: str) -> list:
        """What to show when a topic is selected: its own blocks, and for a book or chapter, what is under it - a book shows its
        introduction and a linked list of its chapters, a chapter shows its sections one after another."""
        t = self.topics[tid]
        out = list(t.blocks)
        if t.level == 0:
            out.append(("h", 3, [("Contents", frozenset())]))
            for c in t.children:
                ct = self.topics[c]
                out.append(("li", False, None, 0, [(ct.title, frozenset({"link:topic:" + c}))]))
        else:
            for c in t.children:
                ct = self.topics[c]
                out.append(("h", 3, [(ct.title, frozenset())]))
                out.extend(ct.blocks)
        return out

    def home_blocks(self) -> list:
        """The page shown first: the books, each with its first line."""
        out = [("p", mdparse.parse_inline("Choose a topic from the contents on the left, or search for a word in the box above it. "
                                          "These are the books:"))]
        for bid in self.books:
            bt = self.topics[bid]
            out.append(("li", False, None, 0, [(bt.title, frozenset({"b", "link:topic:" + bid}))]))
            first = next((b for b in bt.blocks if b[0] == "p"), None)
            if first:
                line = mdparse.plain(first[1])
                out.append(("li", False, None, 1, [(line if len(line) < 200 else line[:197].rstrip() + "...", frozenset({"i"}))]))
        return out

    def neighbors(self, tid: str) -> Tuple[Optional[str], Optional[str]]:
        """(previous, next) topic in reading order, skipping nothing."""
        if tid not in self.topics:
            return None, None
        i = self.order.index(tid)
        return (self.order[i - 1] if i > 0 else None, self.order[i + 1] if i + 1 < len(self.order) else None)

    def find(self, book_hint: str = "", heading_hint: str = "") -> Optional[str]:
        """A topic whose book title contains book_hint and whose title starts with heading_hint (both case-insensitive)."""
        bh, hh = book_hint.lower(), heading_hint.lower()
        for tid in self.order:
            t = self.topics[tid]
            if bh in self.topics[t.book].title.lower() and (not hh or t.title.lower().startswith(hh)):
                return tid
        return None

    def resolve(self, from_tid: Optional[str], target: str) -> Optional[str]:
        """A link target to a topic id: topic:<id>, #anchor (a heading in the same book), file.md or file.md#anchor."""
        if target.startswith("topic:"):
            return target[6:] if target[6:] in self.topics else None
        book = self.topics[from_tid].book if from_tid in self.topics else None
        path, _, anchor = target.partition("#")
        if path:
            book = self.stems.get(slug(os.path.splitext(os.path.basename(path))[0]))
        if book is None:
            return None
        if not anchor:
            return book
        a = slug(anchor)
        for tid in self.order:
            t = self.topics[tid]
            if t.book == book and (slug(t.title) == a or tid.split("/")[-1] == a):
                return tid
        return None

    # ------------------------------------------------------------ search
    @staticmethod
    def terms(query: str) -> List[str]:
        """Words (and "quoted phrases") of a search, lower case."""
        out = []
        for m in re.finditer(r'"([^"]+)"|(\S+)', query.lower()):
            w = (m.group(1) or m.group(2)).strip(".,;:!?()[]")
            if w:
                out.append(w)
        return out

    def search(self, query: str, limit: int = 60) -> List[Hit]:
        """Topics that contain every word of the query (case-insensitive, parts of words match), best first: a word in a
        topic's title counts most, then in its book's title, then how often it appears in the text."""
        terms = self.terms(query)
        if not terms:
            return []
        hits: List[Hit] = []
        for tid in self.order:
            t = self.topics[tid]
            title, text, bt = t.title.lower(), t.text.lower(), self.topics[t.book].title.lower()
            score = 0
            for w in terms:
                n_text = text.count(w)
                n_title = title.count(w)
                if not (n_text or n_title or (t.level > 0 and w in bt)):
                    score = -1
                    break
                score += 12 * (n_title > 0) + 8 * (title == w) + 4 * (title.startswith(w)) + (3 if (w in bt and t.level > 0) else 0) + 2 * min(n_text, 8)
            if score > 0:
                snip, marks = self.snippet(t, terms)
                hits.append(Hit(t, score, snip, marks))
        hits.sort(key=lambda h: (-h.score, h.topic.order))
        return hits[:limit]

    @staticmethod
    def snippet(t: Topic, terms: List[str], width: int = 150) -> Tuple[str, List[Tuple[int, int]]]:
        """About `width` characters of the topic's text around the first match, and where the matches are inside it."""
        flat = re.sub(r"\s+", " ", t.text).strip()
        low = flat.lower()
        pos = min((p for p in (low.find(w) for w in terms) if p >= 0), default=-1)
        if pos < 0:
            snip = flat[:width] + ("..." if len(flat) > width else "")
        else:
            start = max(0, pos - width // 3)
            end = min(len(flat), start + width)
            snip = ("..." if start else "") + flat[start:end] + ("..." if end < len(flat) else "")
        sl = snip.lower()
        marks = []
        for w in terms:
            p = sl.find(w)
            while p >= 0:
                marks.append((p, p + len(w)))
                p = sl.find(w, p + len(w))
        return snip, sorted(marks)

    def context_topic(self, step: int) -> Optional[str]:
        """The topic F1 opens for each page of the application (page numbers as in config_pages.PAGE)."""
        from . import config_pages as CP                             # A2_RCM_Shaker: Test, Monitor and the sensor pages are all there is
        hints = {CP.PAGE["test"]: ("quick start", "2. run the test"), CP.PAGE["monitor"]: ("quick start", "5. the monitor"),
                 CP.PAGE["sensors"]: ("settings and network ports", "6. sensors"), CP.PAGE["lidars"]: ("settings and network ports", "6. sensors"),
                 CP.PAGE["imu_livox"]: ("settings and network ports", "6. sensors")}
        h = hints.get(step)
        return (self.find(*h) if h else None) or (self.books[0] if self.books else None)


_cache: Dict[str, "HelpIndex"] = {}


def load(root: Optional[str] = None, manifest: str = MANIFEST, refresh: bool = False) -> HelpIndex:
    """Read every document in the manifest. Files that are missing are skipped (and listed in .missing)."""
    root = root or project_root()
    key = os.path.abspath(root)
    if key in _cache and not refresh:
        return _cache[key]
    idx = HelpIndex()
    try:
        with open(os.path.join(root, manifest), encoding="utf-8") as f:
            entries = json.load(f).get("books", [])
    except (OSError, ValueError):
        entries = []
    for e in entries:
        path = os.path.join(root, e["file"])
        try:
            with open(path, encoding="utf-8") as f:
                text = f.read()
        except OSError:
            idx.missing.append(e["file"])
            continue
        idx.add_book(text, slug(os.path.splitext(os.path.basename(e["file"]))[0]), e.get("title"), source=e["file"])
    _cache[key] = idx
    return idx
