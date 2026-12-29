"""Every link and picture in the pages of the repository must lead to a file, and every #part to a heading.

    python tools/check_links.py
"""
import re
import sys
from pathlib import Path
from urllib.parse import unquote

ROOT = Path(__file__).resolve().parents[1]
LINK = re.compile(r'\]\(([^)\s]+)\)|(?:src|srcset|href)="([^"]+)"')


def anchors(page):
    """The names that GitHub gives to the headings."""
    text = re.sub(r'(?s)```.*?```', '', page.read_text(encoding='utf-8'))
    names = []
    for h in re.findall(r'(?m)^#+ +(.+)$', text):
        h = re.sub(r'\[([^\]]*)\]\([^)]*\)', r'\1', h).strip().lower()
        names.append(re.sub(r'[^\w\- ]', '', h).replace(' ', '-'))
    return names


def main():
    bad, n = [], 0
    pages = [*ROOT.glob('*.md'), *(ROOT / 'manual').glob('*.md'), *(ROOT / 'media').glob('*.md'), *(ROOT / 'book').glob('*.md'),
             *(ROOT / 'verification').rglob('*.md')]
    for page in pages:
        text = re.sub(r'(?s)```.*?```', '', page.read_text(encoding='utf-8'))
        for link in (a or b for a, b in LINK.findall(text)):
            if re.match(r'https?:|mailto:', link):
                continue
            n += 1
            name, _, part = link.partition('#')
            target = (page.parent / unquote(name)).resolve() if name else page
            if not target.exists() or (part and target.suffix == '.md' and part not in anchors(target)):
                bad.append(f'{page.relative_to(ROOT).as_posix()}: {link}')
    print(f'{len(pages)} pages, {n} links, {len(bad)} broken')
    print('\n'.join(bad))
    return bool(bad)


if __name__ == '__main__':
    sys.exit(main())
