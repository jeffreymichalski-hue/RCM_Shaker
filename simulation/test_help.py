"""The help system: markdown reading, the topic tree, links and search, checked headless (no Tk)."""
import glob, json, os, re, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from src import mdparse as MD, helpsys as H

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def index():
    return H.load(HERE, refresh=True)


def test_inline_styles():
    sp = MD.parse_inline("plain **bold `code` more** and *ital* then [link](other.md#sec) and `x < y`")
    flat = [(t, sorted(s)) for t, s in sp]
    assert ("bold ", ["b"]) in flat and ("code", ["b", "code"]) in flat and (" more", ["b"]) in flat
    assert ("ital", ["i"]) in flat and ("link", ["link:other.md#sec"]) in flat and ("x < y", ["code"]) in flat
    assert MD.plain(sp) == "plain bold code more and ital then link and x < y"
    assert MD.plain(MD.parse_inline("2 * 3 * 4 and a*b")) == "2 * 3 * 4 and a*b"                # stars that are not emphasis stay


def test_block_kinds():
    text = """# Title

Intro line one
continues here.

## Chapter

- one
  wrapped
  - nested
- two

1. first
2. second

```python
x = 1  # **not bold**
```

| A | B |
|---|:-:|
| 1 | two \\| pipe |
| 3 |

> quoted
> text

---

![the picture](images/p.png)
"""
    b = MD.parse(text)
    kinds = [x[0] for x in b]
    assert kinds == ["h", "p", "h", "li", "li", "li", "li", "li", "code", "table", "quote", "hr", "img"], kinds
    assert MD.plain(b[1][1]) == "Intro line one continues here."                                # wrapped lines join
    li = [x for x in b if x[0] == "li"]
    assert [(x[1], x[2], x[3], MD.plain(x[4])) for x in li] == [(False, None, 0, "one wrapped"), (False, None, 1, "nested"),
                                                              (False, None, 0, "two"), (True, 1, 0, "first"), (True, 2, 0, "second")]
    assert b[8][1] == "x = 1  # **not bold**"                                                   # code is not interpreted
    hdr, rows = b[9][1], b[9][2]
    assert [MD.plain(c) for c in hdr] == ["A", "B"] and [MD.plain(c) for c in rows[0]] == ["1", "two | pipe"] and len(rows) == 2
    assert b[11] == ("hr",) and b[12] == ("img", "the picture", "images/p.png")
    assert "two | pipe" in MD.blocks_text(b) and "not bold" in MD.blocks_text(b)


def test_manifest_lists_every_help_file_and_every_book_exists():
    m = json.load(open(os.path.join(HERE, "help", "contents.json")))
    files = [e["file"] for e in m["books"]]
    for f in files:
        assert os.path.exists(os.path.join(HERE, f)), f
    on_disk = sorted("help/" + os.path.basename(p) for p in glob.glob(os.path.join(HERE, "help", "*.md")))
    assert not [f for f in on_disk if f not in files], "a help file is not in contents.json"
    idx = index()
    assert idx.missing == [] and len(idx.books) == len(files) == 8


def test_topic_tree_is_consistent():
    idx = index()
    assert len(idx.order) == len(set(idx.order)) == len(idx.topics) >= 45
    for i, tid in enumerate(idx.order):
        t = idx.topics[tid]
        assert t.level in (0, 1, 2) and (t.level == 0) == (t.parent is None) and tid.startswith(t.book)
        if t.parent:
            assert idx.order.index(t.parent) < i and tid in idx.topics[t.parent].children       # parents come first
            assert idx.topics[t.parent].level == t.level - 1
        assert t.title and "\n" not in t.title
        for c in t.children:
            assert idx.topics[c].parent == tid
    seen, tid = [], idx.order[0]
    while tid:
        seen.append(tid)
        tid = idx.neighbors(tid)[1]
    assert seen == idx.order                                                                    # Next walks the whole contents once
    book = idx.topics[idx.books[3]]
    shown = idx.section_blocks(book.id)
    assert [b for b in shown if b[0] == "li" and MD.plain(b[4]) == idx.topics[book.children[0]].title]   # a book lists its chapters
    chap = next(t for t in idx.topics.values() if t.level == 1 and t.children)
    heads = [MD.plain(b[2]) for b in idx.section_blocks(chap.id) if b[0] == "h"]
    assert heads == [idx.topics[c].title for c in chap.children]                                # a chapter shows its sections in turn


def test_duplicate_headings_get_distinct_ids():
    idx = H.HelpIndex()
    idx.add_book("# B\n\nintro\n\n## Same\n\none\n\n## Same\n\ntwo\n\n### Same\n\nthree\n", "b", source="x/b.md")
    assert [t for t in idx.order] == ["b", "b/same", "b/same-2", "b/same-2/same"]
    assert idx.topics["b/same-2"].text == "two" and idx.resolve("b", "#same") == "b/same"


def test_every_link_and_picture_resolves():
    idx = index()
    bad, n = [], 0
    for tid, t in idx.topics.items():
        for b in t.blocks:
            groups = []
            if b[0] in ("p", "quote"):
                groups.append(b[1])
            elif b[0] == "li":
                groups.append(b[4])
            elif b[0] == "table":
                groups.extend(b[1])
                groups.extend(c for row in b[2] for c in row)
            for spans in groups:
                for _text, st in spans:
                    for s in st:
                        if s.startswith("link:") and not re.match(r"^(https?|mailto):", s[5:]):
                            n += 1
                            if idx.resolve(tid, s[5:]) is None:
                                bad.append((tid, s[5:]))
            if b[0] == "img":
                n += 1
                if not os.path.exists(os.path.join(HERE, os.path.dirname(t.source), b[2])):
                    bad.append((tid, b[2]))
    assert n >= 10 and not bad, bad
    # the links the help builds itself
    for bid in idx.books:
        for b in idx.section_blocks(bid) + idx.home_blocks():
            if b[0] == "li":
                for _t, st in b[4]:
                    for s in st:
                        if s.startswith("link:topic:"):
                            assert idx.resolve(None, s[5:]) in idx.topics


def test_search_semantics_and_ranking():
    idx = index()
    top = idx.search("troubleshooting")[0]
    assert top.topic.id == idx.books[idx.books.index(top.topic.id)] and idx.topics[top.topic.book].title == "Troubleshooting"   # a title match beats mentions
    hits = idx.search("find home")
    assert hits and all("find" in (h.topic.title + h.topic.text).lower() and "home" in (h.topic.title + h.topic.text).lower() for h in hits)
    assert any(idx.topics[h.topic.book].title == "Quick Start" for h in hits[:6])
    assert idx.search("find home zzqx") == [] and idx.search("") == [] and idx.search("   ") == []
    assert {h.topic.id for h in idx.search("WKC")} == {h.topic.id for h in idx.search("wkc")}                   # case-insensitive
    assert idx.search("detect")                                                                               # parts of words match
    phrase = {h.topic.id for h in idx.search('"network ports"')}
    assert phrase and phrase <= {h.topic.id for h in idx.search("network ports")}
    assert len(idx.search("the", limit=7)) <= 7
    for h in idx.search("detection"):
        assert h.score > 0 and all(0 <= a < b <= len(h.snippet) and h.snippet[a:b].lower() in idx.terms("detection") for a, b in h.marks)
        assert (h.marks or "detection" not in h.topic.text.lower()) and len(h.snippet) < 260     # a title-only match has nothing to mark in the text
    scores = [h.score for h in idx.search("motor")]
    assert scores == sorted(scores, reverse=True)


def test_context_help_for_every_page():
    idx = index()
    from src import config_pages as CP
    test, mon = idx.topics[idx.context_topic(CP.PAGE["test"])], idx.topics[idx.context_topic(CP.PAGE["monitor"])]
    assert test.title == "2. Run the test" and mon.title == "5. The Monitor" and idx.topics[test.book].title == "Quick Start"
    for page in ("sensors", "lidars", "imu_livox"):                                            # the sensor pages: Settings' Sensors chapter
        t = idx.topics[idx.context_topic(CP.PAGE[page])]
        assert t.title == "6. Sensors" and idx.topics[t.book].title == "Settings and Network Ports"
    assert idx.context_topic(CP.PAGE["connect"]) in idx.books and idx.context_topic(99) in idx.books     # a page this build does not show: the first book


def test_home_page_lists_every_book():
    idx = index()
    links = [st for b in idx.home_blocks() if b[0] == "li" for _t, st in b[4] for st in [st] if any(s.startswith("link:topic:") for s in st)]
    assert len(links) == len(idx.books)
    assert idx.find("user guide", "4. network ports") and idx.find("nonexistent") is None


def test_whats_new_names_this_version():
    from src import __version__
    text = open(os.path.join(HERE, "help", "95_whats_new.md"), encoding="utf-8").read()
    assert "A2 RCM Shaker %s" % __version__ in text and "v%s" % __version__ in text and "| %s |" % __version__ in text, \
        "update help/95_whats_new.md (the release table and the test checklist) for %s" % __version__
    assert "A2 RCM Shaker %s" % __version__ in open(os.path.join(HERE, "help", "00_welcome.md"), encoding="utf-8").read()


def test_the_help_window_is_wired_in_source():
    gh = open(os.path.join(HERE, "src", "gui_help.py"), encoding="utf-8").read()
    called = set(re.findall(r"self\.(_[a-zA-Z0-9_]+)\(", gh))
    defined = set(re.findall(r"def (_[a-zA-Z0-9_]+)\(", gh))
    tk_attrs = {"_w", "_root", "_register", "_bind", "_configure", "_options", "_nametowidget", "_report_exception"}
    assert not (called - defined - tk_attrs), sorted(called - defined - tk_attrs)
    for need in ("self.idx.search(q)", "self.idx.section_blocks(self.current)", "self.idx.resolve(self.current, target)", "def show_topic(self, tid, terms=None, remember=True):",
                 'w.bind("<Control-f>"', 'w.bind("<F3>"', "def next_mark(self, step=1):"):
        assert need in gh, need
    # a selection made by code arrives at the tree's handler late: it must not add a second history entry
    assert "sel[0] != self.current" in gh


def test_every_picture_in_the_guides_exists():
    import re
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    seen = []
    OURS = ("A2_RCM_Shaker_User_Guide.md",)
    for folder in ("help", "documentation"):
        for f in sorted(os.listdir(os.path.join(here, folder))):
            if not f.endswith(".md") or (folder == "documentation" and f not in OURS):              # other documents may sit in documentation/
                continue
            text = open(os.path.join(here, folder, f), encoding="utf-8").read()
            for alt, src in re.findall(r"^!\[([^\]]*)\]\(([^)]+)\)\s*$", text, re.M):          # a picture on a line of its own, as the help shows them
                path = os.path.normpath(os.path.join(here, folder, src))
                assert os.path.exists(path), "%s/%s: %s" % (folder, f, src)
                seen.append(os.path.basename(path))
    assert "topbar_connection.png" in seen                                                            # the connection state and button


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            fn(); print("ok", name)
