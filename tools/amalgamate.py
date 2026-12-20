"""Generate a standalone C++11 translation unit and C header."""
from pathlib import Path
import re
import shutil
import sys

root = Path(__file__).resolve().parents[1]
src = root / 'src'
out = Path(sys.argv[1]) if len(sys.argv) > 1 else root / 'build' / 'single'
seen = set()


def expand(file):
    if file in seen:
        return
    seen.add(file)
    yield '\n// ' + file.relative_to(root).as_posix() + '\n'
    for line in file.read_text(encoding='utf-8').splitlines(keepends=True):
        match = re.match(r'#include "([^"]+)"', line)
        if match and match[1] != 'shaperesolver.h':
            yield from expand(file.parent / match[1])
        elif not line.startswith('#pragma once'):
            yield line


out.mkdir(parents=True, exist_ok=True)
shutil.copyfile(root / 'include' / 'shaperesolver.h', out / 'shaperesolver.h')
shutil.copyfile(root / 'LICENSE', out / 'LICENSE')
with (out / 'shaperesolver.cpp').open('w', encoding='utf-8') as stream:
    for source in sorted(src.rglob('*.cpp')):
        stream.writelines(expand(source))
