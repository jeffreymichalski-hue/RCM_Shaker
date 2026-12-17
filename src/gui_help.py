"""The Help window: contents on the left, search, and the topic on the right.

Left, either the contents (books, chapters, sections) or - while a search is typed - the topics that match, each with a line of
text around the match. Right, the topic, drawn from markdown: headings, paragraphs, lists, tables, code, pictures and links.
Back and Forward retrace your steps; the words you searched for are highlighted in the topic (F3 steps through them).

The topics and the search live in helpsys.py and the markdown reading in mdparse.py (both tested without Tk); this file is only
the window.
"""
import os
import re
import tkinter as tk
import webbrowser
from tkinter import font as tkfont
from tkinter import ttk

from . import helpsys
from . import theme as T

SEARCH_DELAY_MS = 250


class HelpFrame(ttk.Frame):
    def __init__(self, parent, app=None):
        super().__init__(parent)
        self.app = app
        self.idx = helpsys.load()
        self.current = None                          # topic id shown, None for the welcome page
        self.history, self.pos = [], -1
        self.terms = []                              # the words highlighted in the topic
        self.marks = []                              # text indexes of the highlighted words
        self.mark_i = -1
        self._images, self._tables = [], []
        self._search_after = None
        self._render_after = None
        self._rendered_w = 0
        self._link_n = 0
        self._syncing = False
        self._build()
        self.show_topic(None)

    # ---------------------------------------------------------------- layout
    def _build(self):
        base = tkfont.nametofont("TkDefaultFont")
        fam = base.actual("family")
        mono = tkfont.nametofont("TkFixedFont").actual("family")
        mk = lambda size, **kw: tkfont.Font(family=fam, size=size, **kw)
        self.fonts = {"base": mk(11), "b": mk(11, weight="bold"), "i": mk(11, slant="italic"), "bi": mk(11, weight="bold", slant="italic"),
                      "h1": mk(20, weight="bold"), "h2": mk(16, weight="bold"), "h3": mk(13, weight="bold"), "h4": mk(11, weight="bold"),
                      "code": tkfont.Font(family=mono, size=10), "gap": mk(4), "small": mk(9), "res": mk(10)}

        bar = ttk.Frame(self)
        bar.pack(fill="x", pady=(0, 6))
        self.btn_back = ttk.Button(bar, text="< Back", width=8, command=self.back)
        self.btn_back.pack(side="left")
        self.btn_fwd = ttk.Button(bar, text="Forward >", width=10, command=self.forward)
        self.btn_fwd.pack(side="left", padx=(4, 0))
        ttk.Button(bar, text="Home", width=7, command=lambda: self.show_topic(None)).pack(side="left", padx=(4, 12))
        self.lbl_crumb = ttk.Label(bar, text="", foreground=T.MUTED)
        self.lbl_crumb.pack(side="left", fill="x", expand=True)

        body = ttk.Panedwindow(self, orient="horizontal")
        body.pack(fill="both", expand=True)
        left = ttk.Frame(body)
        body.add(left, weight=0)
        sbar = ttk.Frame(left)
        sbar.pack(fill="x", pady=(0, 6), padx=(0, 6))
        ttk.Label(sbar, text="Search").pack(side="left")
        self.var_q = tk.StringVar()
        self.ent = ttk.Entry(sbar, textvariable=self.var_q)
        self.ent.pack(side="left", fill="x", expand=True, padx=(6, 0))
        self.var_q.trace_add("write", lambda *a: self._schedule_search())
        self.ent.bind("<Return>", lambda e: self._do_search())
        self.ent.bind("<Escape>", lambda e: self.clear_search())

        self.lbox = ttk.Frame(left)                     # holds the contents tree or the results, one at a time
        self.lbox.pack(fill="both", expand=True, padx=(0, 6))
        self.tree = ttk.Treeview(self.lbox, show="tree", selectmode="browse")
        tsb = ttk.Scrollbar(self.lbox, orient="vertical", command=self.tree.yview)
        self.tree.configure(yscrollcommand=tsb.set)
        self.tree_sb = tsb
        self.res = tk.Text(self.lbox, wrap="word", width=36, cursor="arrow", bd=0, highlightthickness=1, state="disabled", font=self.fonts["res"], padx=8, pady=6)
        rsb = ttk.Scrollbar(self.lbox, orient="vertical", command=self.res.yview)
        self.res.configure(yscrollcommand=rsb.set)
        self.res_sb = rsb
        self._fill_tree()
        self.tree.bind("<<TreeviewSelect>>", self._on_tree_select)
        self._show_contents()

        right = ttk.Frame(body)
        body.add(right, weight=1)
        self.txt = tk.Text(right, wrap="word", cursor="arrow", bd=0, highlightthickness=1, padx=18, pady=10, state="disabled",
                           font=self.fonts["base"], spacing2=2, bg=T.BG, fg=T.TEXT)
        sb = ttk.Scrollbar(right, orient="vertical", command=self.txt.yview)
        self.txt.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        self.txt.pack(side="left", fill="both", expand=True)
        self._tags()
        self.txt.bind("<Configure>", self._on_resize)

        self.lbl_status = ttk.Label(self, text="", foreground=T.MUTED)
        self.lbl_status.pack(anchor="w", pady=(4, 0))
        for w in (self.txt, self.tree, self.ent, self.res):
            w.bind("<Control-f>", lambda e: (self.focus_search(), "break")[1])
            w.bind("<F3>", lambda e: (self.next_mark(1), "break")[1])
            w.bind("<Shift-F3>", lambda e: (self.next_mark(-1), "break")[1])
            w.bind("<Alt-Left>", lambda e: (self.back(), "break")[1])
            w.bind("<Alt-Right>", lambda e: (self.forward(), "break")[1])
            w.bind("<Escape>", lambda e: (self.clear_search(), "break")[1] if self.var_q.get() else None)

    def _tags(self):
        t, f = self.txt, self.fonts
        t.tag_configure("h1", font=f["h1"], spacing1=4, spacing3=8, foreground=T.TEXT)
        t.tag_configure("h2", font=f["h2"], spacing1=14, spacing3=6, foreground=T.ACCENT)
        t.tag_configure("h3", font=f["h3"], spacing1=12, spacing3=4, foreground=T.ACCENT)
        t.tag_configure("h4", font=f["h4"], spacing1=8, spacing3=2)
        t.tag_configure("b", font=f["b"])
        t.tag_configure("i", font=f["i"])
        t.tag_configure("bi", font=f["bi"])
        t.tag_configure("code", font=f["code"], background=T.FIELD)
        t.tag_configure("codeblock", font=f["code"], background=T.FIELD, lmargin1=14, lmargin2=14, rmargin=10, spacing1=1, spacing3=1, wrap="char")
        t.tag_configure("link", foreground=T.ACCENT, underline=True)
        t.tag_configure("quote", font=f["i"], lmargin1=24, lmargin2=24, foreground=T.MUTED)
        t.tag_configure("gap", font=f["gap"])
        t.tag_configure("muted", foreground=T.MUTED, font=f["small"])
        for d in range(4):
            t.tag_configure("li%d" % d, lmargin1=16 + 24 * d, lmargin2=34 + 24 * d)
        t.tag_configure("hit", background="#f0c040", foreground="#000000")
        t.tag_raise("hit")
        t.tag_bind("link", "<Enter>", lambda e: t.configure(cursor="hand2"))
        t.tag_bind("link", "<Leave>", lambda e: t.configure(cursor="arrow"))

    # ---------------------------------------------------------------- contents and search lists
    def _fill_tree(self):
        self.tree.delete(*self.tree.get_children())
        for tid in self.idx.order:
            t = self.idx.topics[tid]
            self.tree.insert(t.parent or "", "end", iid=tid, text=t.title, open=False)

    def _show_contents(self):
        self.res.pack_forget()
        self.res_sb.pack_forget()
        self.tree_sb.pack(side="right", fill="y")
        self.tree.pack(side="left", fill="both", expand=True)

    def _show_results(self):
        self.tree.pack_forget()
        self.tree_sb.pack_forget()
        self.res_sb.pack(side="right", fill="y")
        self.res.pack(side="left", fill="both", expand=True)

    def _schedule_search(self):
        if self._search_after is not None:
            self.after_cancel(self._search_after)
        self._search_after = self.after(SEARCH_DELAY_MS, self._do_search)

    def _do_search(self):
        self._search_after = None
        q = self.var_q.get().strip()
        if not q:
            self.clear_search()
            return
        hits = self.idx.search(q)
        terms = self.idx.terms(q)
        r = self.res
        r.configure(state="normal")
        r.delete("1.0", "end")
        for tg in r.tag_names():
            if tg.startswith("res"):
                r.tag_delete(tg)
        r.tag_configure("rt", font=self.fonts["b"], foreground=T.TEXT)
        r.tag_configure("rp", font=self.fonts["small"], foreground=T.MUTED)
        r.tag_configure("rm", background="#f0c040", foreground="#000000")
        r.tag_configure("rsum", font=self.fonts["small"], foreground=T.MUTED, spacing3=6)
        r.insert("end", "%d topic%s contain %s\n" % (len(hits), "" if len(hits) == 1 else "s", " + ".join('"%s"' % w for w in terms)), "rsum")
        for i, h in enumerate(hits):
            tag = "res%d" % i
            r.tag_configure(tag)
            start = r.index("end-1c")
            r.insert("end", h.topic.title + "\n", ("rt", tag))
            crumb = self.idx.breadcrumb(h.topic.id)
            if h.topic.level:
                r.insert("end", crumb + "\n", ("rp", tag))
            at = r.index("end-1c")
            r.insert("end", h.snippet + "\n\n", tag)
            for a, b in h.marks:
                r.tag_add("rm", "%s+%dc" % (at, a), "%s+%dc" % (at, b))
            r.tag_bind(tag, "<Button-1>", lambda e, tid=h.topic.id, ts=terms: self.show_topic(tid, terms=ts))
            r.tag_bind(tag, "<Enter>", lambda e: r.configure(cursor="hand2"))
            r.tag_bind(tag, "<Leave>", lambda e: r.configure(cursor="arrow"))
        if not hits:
            r.insert("end", "\nNothing found. Try fewer or shorter words; parts of words match.", "rp")
        r.configure(state="disabled")
        self._show_results()
        self.terms = terms
        self._highlight()

    def clear_search(self):
        if self._search_after is not None:
            self.after_cancel(self._search_after)
            self._search_after = None
        self.var_q.set("")
        self.terms = []
        self._highlight()
        self._show_contents()

    def focus_search(self):
        self.ent.focus_set()
        self.ent.select_range(0, "end")

    def _on_tree_select(self, _e=None):
        if self._syncing:
            return
        sel = self.tree.selection()
        if sel and sel[0] != self.current:                  # a selection we made ourselves (a link, Back) arrives here late: ignore it
            self.show_topic(sel[0], terms=self.terms if self.var_q.get().strip() else None)

    # ---------------------------------------------------------------- navigation
    def show_topic(self, tid, terms=None, remember=True):
        """Show a topic (None for the welcome page). terms: words to highlight in it."""
        if tid is not None and tid not in self.idx.topics:
            self.lbl_status.configure(text="That topic is not in the help.")
            return
        if terms is not None:
            self.terms = list(terms)
        elif not self.var_q.get().strip():
            self.terms = []
        self.current = tid
        if remember:
            self.history = self.history[:self.pos + 1] + [tid]
            self.pos = len(self.history) - 1
        self._render()
        self._sync_tree()
        self._update_nav()
        self.txt.focus_set()

    def back(self):
        if self.pos > 0:
            self.pos -= 1
            self.show_topic(self.history[self.pos], remember=False)

    def forward(self):
        if self.pos + 1 < len(self.history):
            self.pos += 1
            self.show_topic(self.history[self.pos], remember=False)

    def _update_nav(self):
        self.btn_back.state(["!disabled"] if self.pos > 0 else ["disabled"])
        self.btn_fwd.state(["!disabled"] if self.pos + 1 < len(self.history) else ["disabled"])
        if self.current is None:
            self.lbl_crumb.configure(text="Contents")
            self.lbl_status.configure(text="%d topics in %d books" % (len(self.idx.order), len(self.idx.books)))
        else:
            self.lbl_crumb.configure(text=self.idx.breadcrumb(self.current))
            self.lbl_status.configure(text="Topic %d of %d" % (self.idx.order.index(self.current) + 1, len(self.idx.order)))

    def _sync_tree(self):
        self._syncing = True
        try:
            if self.current is None:
                self.tree.selection_remove(self.tree.selection())
                return
            for t in self.idx.path(self.current)[:-1]:
                self.tree.item(t.id, open=True)
            self.tree.selection_set(self.current)
            self.tree.see(self.current)
        finally:
            self._syncing = False

    def _follow(self, target):
        if re.match(r"^https?://", target):
            webbrowser.open(target)
            return
        tid = self.idx.resolve(self.current, target)
        if tid:
            self.show_topic(tid)
        else:
            self.lbl_status.configure(text="The link %r is not in the help." % target)

    # ---------------------------------------------------------------- drawing a topic
    def _on_resize(self, e):
        if abs(e.width - self._rendered_w) > 40:                  # tables and pictures are sized to the width
            if self._render_after is not None:
                self.after_cancel(self._render_after)
            self._render_after = self.after(200, self._rerender)

    def _rerender(self):
        self._render_after = None
        y = self.txt.yview()[0]
        self._render()
        self.txt.yview_moveto(y)

    def _avail_width(self):
        w = self.txt.winfo_width()
        return max(360, (w if w > 100 else 760) - 60)

    def _render(self):
        t = self.txt
        t.configure(state="normal")
        t.delete("1.0", "end")
        self._images.clear()
        self._tables.clear()
        self._rendered_w = t.winfo_width()
        for tg in t.tag_names():
            if tg.startswith("lnk"):
                t.tag_delete(tg)
        self._link_n = 0
        if self.current is None:
            self._draw([("h", 1, [("A2 RCM Shaker Help", frozenset())])] + self.idx.home_blocks(), "")
        else:
            topic = self.idx.topics[self.current]
            blocks = [("h", 1, [(topic.title, frozenset())])] + self.idx.section_blocks(self.current)
            prev, nxt = self.idx.neighbors(self.current)
            nav = []
            if prev:
                nav.append(("< " + self.idx.topics[prev].title, frozenset({"link:topic:" + prev})))
            if prev and nxt:
                nav.append(("      ", frozenset()))
            if nxt:
                nav.append((self.idx.topics[nxt].title + " >", frozenset({"link:topic:" + nxt})))
            blocks.append(("hr",))
            blocks.append(("p", nav))
            self._draw(blocks, os.path.dirname(topic.source))
        t.configure(state="disabled")
        t.yview_moveto(0)
        self._highlight()

    def _spans(self, spans, extra=()):
        t = self.txt
        for text, st in spans:
            tags = list(extra)
            link = next((s[5:] for s in st if s.startswith("link:")), None)
            if "b" in st and "i" in st:
                tags.append("bi")
            elif "b" in st:
                tags.append("b")
            elif "i" in st:
                tags.append("i")
            if "code" in st:
                tags.append("code")
            if link:
                self._link_n += 1
                name = "lnk%d" % self._link_n
                t.tag_configure(name)
                t.tag_bind(name, "<Button-1>", lambda e, target=link: self._follow(target))
                tags += ["link", name]
            t.insert("end", text, tuple(tags))

    def _draw(self, blocks, source_dir):
        t = self.txt
        for b in blocks:
            k = b[0]
            if k == "h":
                t.insert("end", "".join(x for x, _ in b[2]) + "\n", "h%d" % min(b[1], 4))
            elif k == "p":
                self._spans(b[1])
                t.insert("end", "\n\n", "gap")
            elif k == "li":
                _, ordered, number, depth, spans = b
                d = min(depth, 3)
                t.insert("end", ("%d. " % number if ordered and number else "\u2022 "), "li%d" % d)
                self._spans(spans, ("li%d" % d,))
                t.insert("end", "\n", "li%d" % d)
            elif k == "code":
                t.insert("end", b[1] + "\n", "codeblock")
                t.insert("end", "\n", "gap")
            elif k == "quote":
                self._spans(b[1], ("quote",))
                t.insert("end", "\n\n", "gap")
            elif k == "hr":
                try:
                    f = tk.Frame(t, height=1, width=self._avail_width(), bg=T.EDGE)
                    t.window_create("end", window=f)
                except tk.TclError:
                    pass
                t.insert("end", "\n", "gap")
            elif k == "img":
                self._image(b[1], b[2], source_dir)
            elif k == "table":
                self._table(b[1], b[2])
        t.insert("end", "\n")

    def _image(self, alt, src, source_dir):
        t = self.txt
        try:
            from PIL import Image, ImageTk
            path = os.path.join(helpsys.project_root(), source_dir, src)
            im = Image.open(path).convert("RGBA")
            w = self._avail_width()
            if im.width > w:
                im = im.resize((w, max(1, int(im.height * w / im.width))), Image.LANCZOS)
            ph = ImageTk.PhotoImage(im)
            self._images.append(ph)
            t.image_create("end", image=ph)
            t.insert("end", "\n")
            if alt:
                t.insert("end", alt + "\n", "muted")
        except Exception:
            t.insert("end", "[picture: %s]\n" % (alt or src), "muted")
        t.insert("end", "\n", "gap")

    def _table(self, header, rows):
        """A table as a grid of labels: each column as wide as its longest cell (within limits), text wrapped to the column."""
        t = self.txt
        plain = lambda cell: "".join(x for x, _ in cell)
        try:
            n = len(header)
            cells = [[plain(c) for c in header]] + [[plain(c) for c in r] + [""] * (n - len(r)) for r in rows]
            weights = [max(6, min(48, max(len(r[c]) for r in cells))) for c in range(n)]
            avail = self._avail_width()
            frame = tk.Frame(t, bg=T.EDGE, bd=0, highlightthickness=0)
            tot = float(sum(weights))
            for c in range(n):
                px = max(70, int(avail * weights[c] / tot))
                frame.grid_columnconfigure(c, minsize=px)
                for r, row in enumerate(cells):
                    head = r == 0
                    lab = tk.Label(frame, text=row[c], justify="left", anchor="nw", wraplength=px - 14, padx=6, pady=3,
                                   bg=T.PANEL2 if head else T.FIELD, fg=T.TEXT, font=self.fonts["b"] if head else self.fonts["base"])
                    lab.grid(row=r, column=c, sticky="nsew", padx=1, pady=1)
            self._tables.append(frame)
            t.window_create("end", window=frame)
            t.insert("end", "\n")
        except Exception:
            for row in [header] + rows:
                t.insert("end", "  |  ".join(plain(c) for c in row) + "\n", "codeblock")
        t.insert("end", "\n", "gap")

    # ---------------------------------------------------------------- highlighting
    def _highlight(self):
        t = self.txt
        t.tag_remove("hit", "1.0", "end")
        self.marks, self.mark_i = [], -1
        for w in self.terms:
            pos = "1.0"
            cnt = tk.IntVar()
            while True:
                pos = t.search(w, pos, stopindex="end", nocase=True, count=cnt)
                if not pos or not cnt.get():
                    break
                end = "%s+%dc" % (pos, cnt.get())
                t.tag_add("hit", pos, end)
                self.marks.append(pos)
                pos = end
        self.marks.sort(key=lambda i: tuple(int(x) for x in i.split(".")))
        if self.marks:
            self.next_mark(1)

    def next_mark(self, step=1):
        if not self.marks:
            return
        self.mark_i = (self.mark_i + step) % len(self.marks)
        self.txt.see(self.marks[self.mark_i])
        self.lbl_status.configure(text="match %d of %d in this topic" % (self.mark_i + 1, len(self.marks)))
