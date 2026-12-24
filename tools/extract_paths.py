"""Collect outlines from fonts and SVG files to test with sr-stress and sr-parity.

Writes one outline per line: name, fill rule and SVG path data, separated by tabs.
Fonts require the fontTools package.
"""
import argparse
import html
import re
from pathlib import Path

FONTS = {'.ttf', '.otf', '.ttc', '.otc'}


def glyphs(file, limit):
    from fontTools.pens.svgPathPen import SVGPathPen
    from fontTools.ttLib import TTCollection, TTFont
    collection = file.suffix.lower() in ('.ttc', '.otc')
    for font in TTCollection(file, lazy=True).fonts if collection else [TTFont(file, lazy=True)]:
        glyph_set, names = font.getGlyphSet(), font.getGlyphOrder()
        for name in names[::max(1, len(names) // limit)]:
            pen = SVGPathPen(glyph_set, ntos=lambda v: '%.9g' % v)
            glyph_set[name].draw(pen)
            yield name, 'nonzero', pen.getCommands()


def elements(file, limit):
    text = file.read_text(encoding='utf-8', errors='replace')
    for i, tag in enumerate(re.findall(r'<(?:path|glyph|polygon)\s[^>]*>', text)[:limit]):
        data = re.search(r'\s(?:d|points)\s*=\s*(["\'])(.*?)\1', tag, re.S)
        if data:
            path = ' '.join(html.unescape(data[2]).split())
            even_odd = re.search(r'fill-rule\s*[=:]\s*["\']?\s*evenodd', tag)
            yield i, 'evenodd' if even_odd else 'nonzero', \
                'M' + path + 'Z' if tag.startswith('<polygon') else path


parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
parser.add_argument('output', type=Path)
parser.add_argument('inputs', type=Path, nargs='+', help='fonts, SVG files or folders')
parser.add_argument('--limit', type=int, default=250, help='outlines per file, default 250')
args = parser.parse_args()

seen, sources = set(), 0
args.output.parent.mkdir(parents=True, exist_ok=True)
with args.output.open('w', encoding='utf-8', newline='\n') as stream:
    for source in args.inputs:
        for file in sorted(source.rglob('*')) if source.is_dir() else [source]:
            suffix = file.suffix.lower()
            if suffix != '.svg' and suffix not in FONTS:
                continue
            try:
                for name, rule, path in (elements if suffix == '.svg' else glyphs)(file, args.limit):
                    if path and path not in seen:
                        seen.add(path)
                        stream.write(f'{file.name}:{name}\t{rule}\t{path}\n')
            except ImportError:
                parser.error('Fonts require the fontTools package: pip install fonttools')
            except Exception as error:  # Unreadable or broken files are common.
                print(f'Skipped the rest of {file}: {error!r}')
                continue
            sources += 1
print(f'{len(seen)} outlines from {sources} files')
