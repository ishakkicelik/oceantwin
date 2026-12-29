"""Builds OceanTwin_Book.pdf from chapters/*.md, figures/ and references.yaml.

    python build.py             the whole book
    python build.py wind tide   only these chapters, for a quick look (result in the temporary folder)
    python build.py --guide     the short guide, OceanTwin_Guide.pdf, from guide.yaml and guide/*.md

Needs node (formulas with KaTeX, which lies in tools/katex), Google Chrome (HTML to PDF) and the Python packages
markdown, pyyaml, pygments and pymupdf. Nothing is loaded from the network.

What the chapters may contain besides Markdown:
  $x$                     formula in the text            $$ {#eq:name} ... $$   formula with a number
  [@key] and @key         reference in brackets or in the sentence, from references.yaml
  {eq:name} {fig:name} {tab:name} {ch:name} {sec:name}   links with the number
  @@fig name w=100        picture figures/name.svg|png|jpg, caption in the next lines, end with @@
  @@table name            caption in the first line, then a table, end with @@
  @@example / @@note      a box, end with @@
  @@in ocean.py: jonswap  line that names file and function; the build checks that they exist
  \\index{word}            entry of the index
  {book:waves}            in the guide: "chapter 5 of the book". {Book:waves} begins a sentence, {n:waves} is the number alone
"""
import base64
import html
import json
import os
import re
import subprocess
import sys
import tempfile
from collections import defaultdict
from pathlib import Path

import fitz
import markdown
import yaml

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parent
CORE = PROJECT / 'oceantwin_core' / 'oceantwin_core'
CHROME = r'C:\Program Files\Google\Chrome\Application\chrome.exe'
TEMP = Path(os.environ.get('OCEANTWIN_BOOK_TEMP', Path(tempfile.gettempdir()) / 'oceantwin_book'))
FONTS = Path(r'C:\Windows\Fonts')
MM = 72.0 / 25.4
WIDTH, HEIGHT, INNER, OUTER, TOP, BOTTOM = 170, 240, 21, 17, 23, 21  # mm

GUIDE = '--guide' in sys.argv
MAIN = yaml.safe_load((HERE / 'book.yaml').read_text(encoding='utf-8'))
BOOK = yaml.safe_load((HERE / 'guide.yaml').read_text(encoding='utf-8')) if GUIDE else MAIN
TEXTS = HERE / ('guide' if GUIDE else 'chapters')
OUT = HERE / ('OceanTwin_Guide.pdf' if GUIDE else 'OceanTwin_Book.pdf')
REFS = yaml.safe_load((HERE / 'references.yaml').read_text(encoding='utf-8'))
warnings = []


def warn(text):
    if text not in warnings:
        warnings.append(text)


def slug(text):
    return re.sub(r'[^a-z0-9]+', '-', text.lower()).strip('-')


# ---------------------------------------------------------------- names of functions in the program
def _names_in(path, seen={}):
    if path not in seen:
        text = path.read_text(encoding='utf-8', errors='replace')
        found = set(re.findall(r'^\s*(?:def|class)\s+(\w+)', text, re.M)) | set(re.findall(r'^(\w+)(?:,\s*\w+)*\s*=', text, re.M))
        for line in re.findall(r'^((?:\w+,\s*)+\w+)\s*=', text, re.M):
            found |= set(re.split(r',\s*', line))
        if path.suffix != '.py':
            found |= set(re.findall(r'\b(\w+)\b', text))
        seen[path] = found
    return seen[path]


def find_file(name):
    for folder in (CORE, CORE / 'config', CORE / 'scenarios', CORE / 'maps', CORE / 'gazebo_assets', CORE / 'viewer', PROJECT / 'oceantwin_core' / 'test', PROJECT / 'oceantwin_core', PROJECT / 'tools',
                   PROJECT / 'examples', PROJECT / 'media' / 'scenarios', PROJECT / 'oceantwin_ros' / 'oceantwin_ros', PROJECT / 'oceantwin_ros' / 'launch',
                   PROJECT / 'oceantwin_gazebo' / 'src', PROJECT / 'oceantwin_gazebo' / 'launch', PROJECT, HERE / 'examples'):
        if (folder / name).is_file():
            return folder / name
    return None


class Labels(dict):
    def __setitem__(self, key, value):
        if key in self:
            warn(f'the label {key} is used twice')
        super().__setitem__(key, value)


class Book:
    def __init__(self, only=()):
        self.only, self.math, self.blocks, self.labels = only, [], [], {}
        self.cited, self.index, self.functions = {}, defaultdict(list), defaultdict(list)
        self.toc, self.count = [], 0
        self.figures = self.tables = self.equations = 0

    # ------------------------------------------------------------ pieces that Markdown must not touch
    def keep(self, text, block=False):
        self.blocks.append(text)
        return f'\n\nQQB{len(self.blocks) - 1}QQ\n\n' if block else f'QQI{len(self.blocks) - 1}QQ'

    def formula(self, tex, display=False):
        self.math.append({'tex': tex.strip(), 'display': display})
        return f'QQM{len(self.math) - 1}QQ'

    def anchor(self, kind, word):
        self.count += 1
        name = f'{kind}-{self.count}'
        (self.index if kind == 'ix' else self.functions)[word].append(name)
        return f'<a class="mark" id="{name}"></a>'

    # ------------------------------------------------------------ inline marks
    def inline(self, text):
        def code(m):
            return self.keep('<code>' + html.escape(m[1]).replace('/', '/<wbr>').replace('_', '_<wbr>') + '</code>')
        text = re.sub(r'`([^`\n]+)`', code, text)
        text = re.sub(r'(?<![\\$])\$(?!\$)(.+?)(?<!\\)\$', lambda m: self.formula(m[1]), text, flags=re.S)
        chapters = [c for p in MAIN['parts'] for c in p['chapters']]
        text = re.sub(r'\{([Bb]ook|n):(\w+)\}', lambda m: {'n': '', 'b': 'chapter\u00a0', 'B': 'Chapter\u00a0'}[m[1][0]] + str(chapters.index(m[2]) + 1) + ('' if m[1] == 'n' else ' of the book'), text)
        text = re.sub(r'\{(eq|fig|tab|ch|sec|part|ex):([\w-]+)\}', lambda m: self.keep(f'QQR{m[1]}:{m[2]}QQ'), text)
        text = re.sub(r'\[(@[\w-]+(?:\s*;\s*@[\w-]+)*)(,[^\]]*)?\]', self._brackets, text)
        text = re.sub(r'(?<![\w@/.])@([a-z][\w-]*)', lambda m: self._cite(m[1], False) if m[1] in REFS or re.search(r'\d{4}', m[1]) else m[0], text)
        text = re.sub(r'\\index\{([^}]*)\}', lambda m: self.keep(self.anchor('ix', m[1])), text)
        # a number and its unit stay on one line
        text = re.sub(r'(?<=\d) (?=(?:m|s|kg|N|kN|MN|W|kW|MW|V|A|Hz|kHz|kn|km|cm|mm|nmi|Nm|kNm|Pa|lm|deg|degrees|rad|dB|MB|GB|°C|%|h)(?:[/²³ .,;:)]|$))', '\u00a0', text, flags=re.M)
        text = re.sub(r'(?<=\d\u00a0)(N|kN|kg|rad) (?=(?:m|s)(?:[²³]|\b))', '\\1\u00a0', text)
        return text

    def _cite(self, key, inside):
        r = REFS.get(key)
        if r is None:
            warn(f'reference {key} is missing')
            return key
        self.cited[key] = True
        year = r.get('year')
        tail = '' if not year else f', {year}' if inside else f' ({year})'
        return self.keep(f'<a class="cite" href="#ref-{key}">{r["short"]}{tail}</a>')

    def _brackets(self, m):
        keys = re.findall(r'@([\w-]+)', m[1])
        return '(' + '; '.join(self._cite(k, True) for k in keys) + (m[2] or '') + ')'

    # ------------------------------------------------------------ blocks
    def _where(self, line):
        out = []
        for part in line.split(';'):
            name, _, functions = part.strip().partition(':')
            name, path = name.strip(), find_file(name.strip())
            if path is None:
                warn(f'file {name} does not exist')
            shown = []
            for f in [f.strip() for f in functions.split(',') if f.strip()]:
                if path is not None and not all(p in _names_in(path) for p in f.split('.')):
                    warn(f'{f} is not in {name}')
                shown.append(self.anchor('fn', f'{name}|{f}') + f'<code>{html.escape(f)}</code>')
            if not shown:
                out.append(self.anchor('fn', f'{name}|') + f'<code>{name}</code>')
            else:
                out.append(f'<code>{name}</code>: ' + ', '.join(shown))
        return self.keep(f'<p class="where"><span class="label">In the code</span> {"; ".join(out)}</p>', True)

    def _figure(self, name, options, body):
        self.figures += 1
        number = f'{self.chapter}.{self.figures}' if self.chapter else str(self.figures)
        self.labels[f'fig:{name}'] = number
        if not self.only or True:
            path = next((HERE / 'figures' / f'{name}{s}' for s in ('.svg', '.png', '.jpg') if (HERE / 'figures' / f'{name}{s}').is_file()), None)
        if path is None:
            warn(f'figure {name} is missing')
            picture = f'<div class="missing">{name}</div>'
        else:
            width = re.search(r'w=(\d+)', options)
            kind = ' class="photo"' if path.suffix == '.jpg' else ''
            picture = f'<img{kind} src="{path.as_uri()}" style="width:{width[1] if width else 100}%">'
        text = markdown.markdown(self.inline(body.strip()))
        text = re.sub(r'^<p>', f'<p><b>Figure {number}</b>&ensp;', text)
        return self.keep(f'<figure id="fig-{name}">{picture}<figcaption>{text}</figcaption></figure>', True)

    def _table(self, name, options, body):
        self.tables += 1
        number = f'{self.chapter}.{self.tables}' if self.chapter else str(self.tables)
        self.labels[f'tab:{name}'] = number
        caption, _, rest = body.strip().partition('\n\n')
        text = markdown.markdown(self.inline(caption))
        text = re.sub(r'^<p>', f'<p><b>Table {number}</b>&ensp;', text)
        table = markdown.markdown(self.inline(rest), extensions=['tables', 'attr_list'])
        kind = ' '.join(re.findall(r'\b(small|long|wide|first)\b', options))
        if not re.sub(r'<[^>]*>', '', table[table.index('<thead>'):table.index('</thead>')]).strip():
            table = re.sub(r'<thead>.*?</thead>', '', table, flags=re.S)  # a table without words in its head
        return self.keep(f'<div class="table {kind}" id="tab-{name}"><div class="caption">{text}</div>{table}</div>', True)

    def _code(self, m):
        from pygments import highlight
        from pygments.formatters import HtmlFormatter
        from pygments.lexers import get_lexer_by_name
        language, text = m[1] or 'text', m[2]
        if max(map(len, text.splitlines() or [''])) > 76:
            warn(f'long code line in chapter {self.chapter}: {max(text.splitlines(), key=len)[:60]}')
        body = highlight(text, get_lexer_by_name({'console': 'text', 'shell': 'text'}.get(language, language)), HtmlFormatter(nowrap=True))
        long = ' long' if text.count('\n') > 24 else ''  # a long listing may run over two pages
        return self.keep(f'<pre class="code {language}{long}"><code>{body.rstrip()}</code></pre>', True)

    def chapter_html(self, entry, number):
        text = (TEXTS / f'{entry}.md').read_text(encoding='utf-8')
        self.chapter, self.figures, self.tables, self.equations = number, 0, 0, 0
        text = re.sub(r'^```(\w*)\n(.*?)^```$', self._code, text, flags=re.S | re.M)
        text = re.sub(r'<!--.*?-->', '', text, flags=re.S)

        def equation(m):
            tex, name = m[2], m[1]
            if name is None:
                return self.keep(f'<div class="equation">{self.formula(tex, True)}</div>', True)
            self.equations += 1
            n = f'{number}.{self.equations}' if number else str(self.equations)
            self.labels[f'eq:{name}'] = n
            return self.keep(f'<div class="equation" id="eq-{name}">{self.formula(tex, True)}<span class="number">({n})</span></div>', True)
        text = re.sub(r'^\$\$(?:\s*\{#eq:([\w-]+)\})?\s*\n(.*?)\n\$\$$', equation, text, flags=re.S | re.M)
        text = re.sub(r'^@@in ([^\n]+)$', lambda m: self._where(m[1]), text, flags=re.M)

        def directive(m):
            kind, _, options = m[1].strip().partition(' ')
            body = m[2]
            if kind == 'fig':
                return self._figure(options.split()[0], options, body)
            if kind == 'table':
                return self._table(options.split()[0], options, body)
            return self.keep(f'<div class="box {kind}">' + markdown.markdown(self.inline(body), extensions=['tables', 'attr_list']) + '</div>', True)
        text = re.sub(r'^@@(\w[^\n]*)\n(.*?)^@@$', directive, text, flags=re.S | re.M)

        sections = []

        def heading(m):
            level, title, label = len(m[1]), m[2].strip(), m[3]
            plain = re.sub(r'[`$]', '', title)
            if level == 1:
                name = f'ch-{entry}'
                self.labels[f'ch:{entry}'] = str(number) if number else plain
                self.toc.append((1, str(number) if number else '', plain, name, entry))
                n = f'<div class="chapter-number">{number}</div>' if number else ''
                return self.keep(f'<header class="opener">{n}<h1 id="{name}">{self.inline(title)}</h1></header>', True)
            if level == 2:
                sections.append(title)
                n = f'{number}.{len(sections)}' if number else ''
                name = f'sec-{label}' if label else f'sec-{entry}-{len(sections)}'
                if label:
                    self.labels[f'sec:{label}'] = n or plain
                self.toc.append((2, n, plain, name, entry))
                n = f'<span class="n">{n}</span>' if n else ''
                return self.keep(f'<h2 id="{name}">{n}{self.inline(title)}</h2>', True)
            return self.keep(f'<h{level}>{self.inline(title)}</h{level}>', True)
        text = re.sub(r'^(#{1,4}) (.+?)(?:\s*\{#(?:sec:|ch:)?([\w-]+)\})?$', heading, text, flags=re.M)
        body = markdown.markdown(self.inline(text), extensions=['tables', 'attr_list', 'def_list', 'sane_lists', 'smarty'],
                                 extension_configs={'smarty': {'smart_dashes': False}})
        return f'<section class="chapter {entry}" style="page:c-{entry}">{body}</section>'

    # ------------------------------------------------------------ the end of the work
    def finish(self, text):
        for _ in range(6):
            text = re.sub(r'<p>\s*QQB(\d+)QQ\s*</p>', lambda m: self.blocks[int(m[1])], text)
            text = re.sub(r'QQ[BI](\d+)QQ', lambda m: self.blocks[int(m[1])], text)
        # a line that ends with a colon stays with the listing below it
        text = re.sub(r'<p>((?:(?!</?p\b).)*:)</p>(\s*<pre class="code)', r'<p class="lead">\1</p>\2', text, flags=re.S)

        def link(m):
            kind, name = m[1], m[2]
            n = self.labels.get(f'{kind}:{name}')
            word = {'eq': 'Eq.', 'fig': 'Figure', 'tab': 'Table', 'ch': 'Chapter', 'sec': 'Section', 'part': 'Part'}[kind]
            if n is None:
                if not self.only:
                    warn(f'link {kind}:{name} leads nowhere')
                return f'{word}&nbsp;?'
            n = f'({n})' if kind == 'eq' else n
            return f'<a class="ref" href="#{kind}-{name}">{word}&nbsp;{n}</a>'
        text = re.sub(r'QQR(\w+):([\w-]+)QQ', link, text)
        done = subprocess.run(['node', str(HERE / 'tools' / 'math.mjs')], input=json.dumps(self.math), capture_output=True, text=True, encoding='utf-8', check=True)
        formulas = json.loads(done.stdout)
        for f, source in zip(formulas, self.math):
            if f.startswith('ERROR'):
                warn(f'formula {source["tex"][:60]}: {f}')
        # punctuation stays on the line of the formula
        text = re.sub(r'QQM(\d+)QQ([.,;:)]*)', lambda m: (f'<span class="nb">{formulas[int(m[1])]}{m[2]}</span>' if m[2] else formulas[int(m[1])]), text)
        return text


# ---------------------------------------------------------------- lists at the front and the back
def contents_html(book, pages):
    out, part = [], None
    parts = {p['chapters'][0]: (i, p['title']) for i, p in enumerate(BOOK['parts'], 1) if 'title' in p}
    for level, n, title, name, entry in book.toc:
        if entry == 'contents':
            continue
        page = pages.get(name, 0)
        if level == 1 and entry in parts:
            i, words = parts[entry]
            out.append(f'<a class="toc-part" href="#part-{i}"><span class="t"><b>Part {i}</b>&ensp;{words}</span><span class="p">{pages.get(f"part-{i}", 0) or "000"}</span></a>')
        if level == 2 and (GUIDE or entry in BOOK.get('no_sections', [])):
            continue
        out.append(f'<a class="toc-{level}" href="#{name}"><span class="n">{n}</span><span class="t">{html.escape(title)}</span><span class="d"></span><span class="p">{page or "000"}</span></a>')
    return '<section class="chapter contents" style="page:c-contents"><header class="opener"><h1 id="ch-contents">Contents</h1></header>' + ''.join(out) + (f'<div class="about">{markdown.markdown(BOOK["imprint"])}</div>' if GUIDE else '') + '</section>'


def references_html(book):
    out = []
    keys = [k for k in REFS if k in book.cited] if not book.only else list(book.cited)
    for k in REFS:
        if k not in book.cited and not book.only:
            warn(f'reference {k} is not used')
    for k in sorted(keys, key=lambda k: (REFS[k].get('sort', REFS[k]['short']).lower(), str(REFS[k].get('year')))):
        r = REFS[k]
        text = markdown.markdown(r['text'])[3:-4]
        link = r.get('doi') and f'https://doi.org/{r["doi"]}' or r.get('url')
        tail = f' <a class="url" href="{html.escape(link)}">{html.escape(link).replace("/", "/<wbr>").replace("_", "_<wbr>").replace("=", "=<wbr>").replace("-", "-<wbr>")}</a>' if link else ''
        used = f'<span class="used">{r["used"]}</span>' if r.get('used') else ''
        out.append(f'<p class="reference" id="ref-{k}">{text}{tail}{used}</p>')
    return ('<section class="chapter references" style="page:c-references"><header class="opener"><h1 id="ch-references">References</h1></header>'
            f'<p>{BOOK["references_note"]}</p>' + ''.join(out) + '</section>')


def _pages_of(names, pages):
    out, last = [], None
    for n in names:
        p = pages.get(n, 0)
        if p != last:
            out.append(f'<a href="#{n}">{p or "000"}</a>')
        last = p
    return ', '.join(out)


def functions_html(book, pages):
    files = defaultdict(list)
    for key, names in book.functions.items():
        f, _, name = key.partition('|')
        files[f].append((name, names))
    out = []
    for f in sorted(files, key=str.lower):
        rows = sorted(files[f], key=lambda x: x[0].lower())
        head = next((n for w, n in rows if not w), None)
        out.append(f'<div class="ix-file"><p class="ix-head"><code>{f}</code>{", " + _pages_of(head, pages) if head else ""}</p>'
                   + ''.join(f'<p class="ix"><code>{w}</code>, {_pages_of(n, pages)}</p>' for w, n in rows if w) + '</div>')
    return ('<section class="chapter index" style="page:c-functions"><header class="opener"><h1 id="ch-functions">Files and functions</h1></header>'
            f'<p>{BOOK["functions_note"]}</p><div class="columns">' + ''.join(out) + '</div></section>')


def index_html(book, pages):
    tree = defaultdict(dict)
    for word, names in book.index.items():
        a, _, b = word.partition('!')
        tree[a][b] = names
    out, letter = [], ''
    for a in sorted(tree, key=lambda w: re.sub(r'^\W+', '', w).lower()):
        first = re.sub(r'^\W+', '', a)[0].upper()
        if first != letter:
            letter = first
            out.append(f'<p class="ix-letter">{letter}</p>')
        rows = tree[a]
        out.append(f'<p class="ix">{html.escape(a)}{", " + _pages_of(rows[""], pages) if "" in rows else ""}</p>')
        out += [f'<p class="ix sub">{html.escape(b)}, {_pages_of(rows[b], pages)}</p>' for b in sorted(rows, key=str.lower) if b]
    return ('<section class="chapter index" style="page:c-index"><header class="opener"><h1 id="ch-index">Index</h1></header>'
            '<div class="columns">' + ''.join(out) + '</div></section>')


def cover_html():
    b = BOOK
    art = HERE / 'figures' / 'cover_lines.svg'
    photo = HERE / 'figures' / 'cover_photo.jpg'
    light, dark = ((HERE.parent / 'media' / f'{name}.svg').as_uri() for name in ('logo', 'logo_dark'))
    return (f'<section class="cover" style="page:cover"><div class="photo" style="background-image:url({photo.as_uri()})"></div>'
            f'<img class="lines" src="{art.as_uri()}"><div class="words"><div class="title">{b["title"]}</div><div class="subtitle">{b["subtitle"]}</div>'
            f'<div class="author">{b["author"]}</div><img class="logo" src="{dark}"></div></section>' + ('' if GUIDE else
            f'<section class="title-page" style="page:title"><img class="logo" src="{light}"><div class="title">{b["title"]}</div><div class="subtitle">{b["subtitle"]}</div>'
            f'<div class="author">{b["author"]}</div><div class="year">{b["year"]}</div></section>'
            f'<section class="imprint" style="page:imprint">{markdown.markdown(b["imprint"])}</section>'))


def part_html(i, p):
    art = HERE / 'figures' / f'{p["art"]}.svg'
    chapters = ''
    return (f'<section class="part" style="page:part{i}" id="part-{i}"><img class="lines" src="{art.as_uri()}"><div class="words"><div class="number">Part {i}</div>'
            f'<div class="title">{p["title"]}</div><div class="text">{markdown.markdown(p["text"])}</div>'
            f'<div class="art">{p["art_note"]}</div></div></section>{chapters}')


def order():
    """All chapters with their numbers, in the order of the book. The parts stand before their first chapter."""
    out, n = [('front', None, c) for c in BOOK['front']], 0
    for i, p in enumerate(BOOK['parts'], 1):
        if 'title' in p:
            out.append(('part', i, p))
        for c in p['chapters']:
            n += 1
            out.append(('chapter', n, c))
    return out


def assemble(only, pages):
    book = Book(only)
    body, places = [], {}
    if not only:
        body.append(cover_html())
    for kind, n, x in order():
        if kind == 'part':
            book.labels[f'part:{n}'] = str(n)
            if not only:
                body.append(part_html(n, x))
            continue
        if only and x not in only:
            continue
        if x == 'contents':
            places['contents'] = len(body)
            body.append('')
        elif (TEXTS / f'{x}.md').is_file():
            body.append(book.chapter_html(x, n))
        else:
            warn(f'chapter {x} is not written yet')
    text = '\n'.join(body[:places.get('contents', 0)])
    rest = '\n'.join(body[places.get('contents', -1) + 1:])
    rest = book.finish(rest)
    back = '' if GUIDE else references_html(book)
    if not only:
        if not GUIDE:
            for name, title in (('references', 'References'), ('functions', 'Files and functions'), ('index', 'Index')):
                book.toc.append((1, '', title, f'ch-{name}', name))
            back += functions_html(book, pages) + index_html(book, pages)
        text += contents_html(book, pages)
    # Chrome writes named places into the PDF only for the targets of links
    targets = {'ch-contents'} | {n for v in list(book.index.values()) + list(book.functions.values()) for n in v} | {t[3] for t in book.toc} | {
        re.sub(':', '-', k, count=1) for k in book.labels}
    hidden = '<div class="targets">' + ''.join(f'<a href="#{t}">.</a>' for t in sorted(targets)) + '</div>'
    css = (HERE / 'style.css').read_text(encoding='utf-8')
    page = (f'@page {{ size: {WIDTH}mm {HEIGHT}mm; margin: {TOP}mm {OUTER}mm {BOTTOM}mm {INNER}mm; }}\n'
            f'@page :left {{ margin-left: {OUTER}mm; margin-right: {INNER}mm; }}\n')
    for name in ['cover', 'title', 'imprint'] + [f'part{i}' for i in range(1, len(BOOK['parts']) + 1)]:
        page += f'@page {name} {{ margin: 0; }}\n@page {name}:left {{ margin: 0; }}\n'
    katex = (HERE / 'tools' / 'katex' / 'katex.min.css').as_uri()
    return book, ('<!DOCTYPE html><html lang="en"><head><meta charset="utf-8">'
                  f'<title>{BOOK["title"]}: {BOOK["subtitle"]}</title><link rel="stylesheet" href="{katex}"><style>{page}{css}</style></head>'
                  f'<body{" class=guide" if GUIDE else ""}>{text}{rest}{back}{hidden}</body></html>')


def print_pdf(text, name):
    TEMP.mkdir(parents=True, exist_ok=True)
    source, target = TEMP / f'{name}.html', TEMP / f'{name}.pdf'
    source.write_text(text, encoding='utf-8')
    target.unlink(missing_ok=True)
    subprocess.run([CHROME, '--headless=new', '--disable-gpu', '--no-first-run', '--allow-file-access-from-files', f'--user-data-dir={TEMP / "chrome"}',
                    '--no-pdf-header-footer', '--virtual-time-budget=20000', f'--print-to-pdf={target}', source.as_uri()],
                   check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=600)  # no pipes: a helper of Chrome can keep them open
    return target


MEASURE = '''<script>window.onload = async () => { await document.fonts.ready; const out = [];
for (const e of document.querySelectorAll('.equation')) { const k = e.querySelector('.katex-html'); if (!k) continue;
  let r = 0; for (const b of k.querySelectorAll(':scope > .base, :scope > .newline + .base')) r = Math.max(r, b.getBoundingClientRect().right - e.getBoundingClientRect().left);
  if (r > 122 * 3.78) out.push(e.id + ' (' + Math.round(r / 3.78) + ' mm)'); }
for (const e of document.querySelectorAll('table, pre, h1, h2, .where, p')) if (e.scrollWidth > e.clientWidth + 2) out.push('too wide: ' + e.tagName + ' ' + e.textContent.slice(0, 50));
document.title = 'WIDE ' + out.join(' | '); }</script>'''


def too_wide(text):
    """Names of the formulas and tables that do not fit into the width of the page."""
    page = TEMP / 'measure.html'
    page.write_text(text.replace('</body>', MEASURE + '</body>').replace('<body', f'<body style="width:{WIDTH - INNER - OUTER}mm"', 1), encoding='utf-8')
    dump = TEMP / 'measure.txt'
    with open(dump, 'wb') as out:
        subprocess.run([CHROME, '--headless=new', '--disable-gpu', '--no-first-run', '--allow-file-access-from-files', f'--user-data-dir={TEMP / "chrome"}',
                        '--virtual-time-budget=20000', '--window-size=1200,1000', '--dump-dom', page.as_uri()], stdout=out, stderr=subprocess.DEVNULL, timeout=300)
    found = re.search(r'<title>WIDE (.*?)</title>', dump.read_text(encoding='utf-8', errors='replace'), re.S)
    for x in (found[1].split(' | ') if found and found[1] else [] if found else ['the measurement did not work']):
        if x.strip():
            warn('does not fit: ' + x)


def pages_in(path):
    with fitz.open(path) as d:
        return {k: v['page'] + 1 for k, v in d.resolve_names().items()}, len(d)


def finish_pdf(book, source, target, pages):
    """Running heads, page numbers, bookmarks and the facts about the book."""
    d = fitz.open(source)
    if not book.only:
        while d[-1].get_text().replace('.', '').strip() == '':  # the page with the hidden links
            d.delete_page(-1)
    sans, bold = str(FONTS / 'SourceSansPro-Regular.ttf'), str(FONTS / 'SourceSansPro-SemiBold.ttf')
    fs, fb = fitz.Font(fontfile=sans), fitz.Font(fontfile=bold)
    chapters = sorted((pages[t[3]], t[1], t[2]) for t in book.toc if t[0] == 1 and t[3] in pages)
    parts = {} if book.only else {pages[f'part-{i}']: i for i in range(1, len(BOOK['parts']) + 1) if f'part-{i}' in pages}
    openers = {c[0] for c in chapters}
    ink, grey = (0.10, 0.13, 0.16), (0.38, 0.42, 0.46)
    for i, page in enumerate(d, 1):
        if (not book.only and i <= (1 if GUIDE else 3)) or i in parts:
            continue
        page.wrap_contents()
        left = i % 2 == 0
        x0, x1 = (OUTER, WIDTH - INNER) if left else (INNER, WIDTH - OUTER)
        number = str(i)
        y = (HEIGHT - 11.5) * MM
        x = x0 * MM if left else x1 * MM - fb.text_length(number, 9)
        w = fitz.TextWriter(page.rect)
        w.append((x, y), number, font=fb, fontsize=9)
        w.write_text(page, color=ink)
        if i in openers:
            continue
        current = [c for c in chapters if c[0] <= i]
        if not current:
            continue
        _, n, title = current[-1]
        part = [p for p in parts if p <= i]
        text = f'{n}   {title}' if n else title
        if left and part and n:
            text = f'Part {parts[max(part)]}   {BOOK["parts"][parts[max(part)] - 1]["title"]}'
        w = fitz.TextWriter(page.rect)
        x = x0 * MM if left else x1 * MM - fs.text_length(text, 8.2)
        w.append((x, 14.2 * MM), text, font=fs, fontsize=8.2)
        w.write_text(page, color=grey)
        page.draw_line((x0 * MM, 16.4 * MM), (x1 * MM, 16.4 * MM), color=(0.78, 0.81, 0.77), width=0.4)
    toc, starts = [], {p['chapters'][0]: (i, p['title']) for i, p in enumerate(BOOK['parts'], 1) if 'title' in p}
    for level, n, title, name, entry in book.toc:
        if name not in pages:
            continue
        if level == 1 and entry in starts and not book.only:
            i, words = starts[entry]
            toc.append([1, f'Part {i}  {words}', pages[f'part-{i}']])
        inside = level + (1 if n and starts and not book.only else 0)
        toc.append([inside, f'{n}  {title}' if n else title, pages[name]])
    if not book.only:
        toc.insert(0, [1, 'Cover', 1])
        toc.insert(1, [1, 'Contents', pages['ch-contents']])
    last = 0
    for t in toc:
        t[0] = min(t[0], last + 1)
        last = t[0]
    d.set_toc(toc, collapse=1)
    d.set_metadata({'title': f'{BOOK["title"]}: {BOOK["subtitle"]}', 'author': BOOK['author'], 'subject': BOOK['subtitle'], 'keywords': BOOK['keywords'], 'creator': '', 'producer': ''})
    d.subset_fonts()
    d.save(target, garbage=3, deflate=True)
    return len(d)


def main(only):
    pages, target = {}, OUT if not only else TEMP / 'part.pdf'
    for turn in range(1 if only else 3):
        book, text = assemble(only, pages)
        source = print_pdf(text, 'part_raw' if only else 'guide_raw' if GUIDE else 'book_raw')
        found, count = pages_in(source)
        same, pages = found == pages, found
        print(f'turn {turn + 1}: {count} pages')
        if same:
            break
    too_wide(text)
    n = finish_pdf(book, source, target, pages)
    for w in warnings:
        print('  !', w)
    print(target, n, 'pages', f'{target.stat().st_size / 1e6:.1f} MB')


if __name__ == '__main__':
    main(tuple(a for a in sys.argv[1:] if a != '--guide'))
