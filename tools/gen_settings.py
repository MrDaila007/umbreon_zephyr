#!/usr/bin/env python3
"""Generate the settings tables derived from shared/settings_params.def.

The car firmware expands the .def file directly with X-macros. This script
renders the copies that cannot include C:
  - the `var SP=[...]` parameter table in esp8266/main/web_ui.cpp
    (between `// <settings-params>` and `// </settings-params>`);
  - the settings table in docs/wifi-protocol.md
    (between `<!-- settings-params:begin -->` and `<!-- settings-params:end -->`).

Usage:
  python3 tools/gen_settings.py           rewrite the outputs
  python3 tools/gen_settings.py --check   exit 1 if an output is stale
"""
import argparse
import json
import os
import re
import sys
from dataclasses import dataclass, field
from typing import List, Tuple, Union

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEF_PATH = os.path.join(ROOT, 'shared', 'settings_params.def')
WEB_PATH = os.path.join(ROOT, 'esp8266', 'main', 'web_ui.cpp')
DOCS_PATH = os.path.join(ROOT, 'docs', 'wifi-protocol.md')

WEB_BEGIN, WEB_END = '// <settings-params>', '// </settings-params>'
DOCS_BEGIN, DOCS_END = '<!-- settings-params:begin -->', '<!-- settings-params:end -->'

TYPES = {'INT': 'i', 'FLOAT': 'f', 'BOOL': 'b', 'U8': 'e'}
SWITCH_TYPES = ('BOOL', 'U8')
OLED_LABEL_MAX = 10
PARAM_ARGS = ('key', 'field', 'type', 'lo', 'hi', 'default', 'step', 'step_fast', 'scale',
              'oled', 'web', 'unit', 'doc', 'tip')
STRING_ARGS = ('oled', 'web', 'unit', 'doc', 'tip')
NUMBER_ARGS = ('lo', 'hi', 'default', 'step', 'step_fast', 'scale')
IDENT = re.compile(r'[A-Za-z_][A-Za-z0-9_]*')
NUMBER = re.compile(r'-?\d+(?:\.\d+)?')
STRING = re.compile(r'"((?:[^"\\\n]|\\["\\])*)"')
MACRO = re.compile(r'\b(SETTINGS_GROUP_BEGIN|SETTINGS_GROUP_END|SETTINGS_PARAM)\s*\(')

Number = Union[int, float]


class DefError(Exception):
    """The .def file or an output file does not have the expected shape."""


@dataclass
class Param:
    key: str
    field: str
    type: str
    lo: Number
    hi: Number
    default: Number
    default_text: str
    step: Number
    step_fast: Number
    scale: Number
    oled: str
    web: str
    unit: str
    doc: str
    tip: str


@dataclass
class Group:
    id: str
    name: str
    icon: str
    params: List[Param] = field(default_factory=list)


def read(path: str) -> str:
    with open(path, encoding='utf-8') as f:
        return f.read()


def _strip_comments(text: str) -> str:
    """Blank out comments (keeping newlines for line numbers); strings stay intact."""
    out, i, n = [], 0, len(text)
    while i < n:
        c = text[i]
        if c == '"':
            j = i + 1
            while j < n and text[j] not in '"\n':
                j += 2 if text[j] == '\\' else 1
            out.append(text[i:j + 1])
            i = j + 1
        elif text.startswith('/*', i):
            j = text.find('*/', i + 2)
            if j < 0:
                raise DefError('unterminated /* comment')
            out.append(re.sub(r'[^\n]', ' ', text[i:j + 2]))
            i = j + 2
        elif text.startswith('//', i):
            j = text.find('\n', i)
            j = n if j < 0 else j
            out.append(' ' * (j - i))
            i = j
        else:
            out.append(c)
            i += 1
    return ''.join(out)


def _strip_preprocessor(text: str) -> str:
    return '\n'.join('' if line.lstrip().startswith('#') else line
                     for line in text.split('\n'))


def _line(text: str, pos: int) -> int:
    return text.count('\n', 0, pos) + 1


def _split_args(text: str, start: int) -> Tuple[List[str], int]:
    """Split macro arguments starting after '('; returns (args, index after ')')."""
    args, cur, i, n = [], [], start, len(text)
    while i < n:
        c = text[i]
        if c == '"':
            j = i + 1
            while j < n and text[j] not in '"\n':
                j += 2 if text[j] == '\\' else 1
            if j >= n or text[j] != '"':
                raise DefError(f'line {_line(text, i)}: unterminated string')
            cur.append(text[i:j + 1])
            i = j + 1
            continue
        if c in '()':
            if c == '(':
                raise DefError(f'line {_line(text, i)}: nested parentheses are not supported')
            args.append(''.join(cur).strip())
            return args, i + 1
        if c == ',':
            args.append(''.join(cur).strip())
            cur = []
        else:
            cur.append(c)
        i += 1
    raise DefError(f'line {_line(text, start)}: missing ")"')


def _string(arg: str, where: str) -> str:
    m = STRING.fullmatch(arg)
    if not m:
        raise DefError(f'{where}: expected one plain string literal, got {arg!r}')
    return re.sub(r'\\(["\\])', r'\1', m.group(1))


def _ident(arg: str, where: str) -> str:
    if not IDENT.fullmatch(arg):
        raise DefError(f'{where}: expected an identifier, got {arg!r}')
    return arg


def _number(arg: str, where: str) -> Number:
    if not NUMBER.fullmatch(arg):
        raise DefError(f'{where}: expected a numeric literal (no macros or suffixes), got {arg!r}')
    return float(arg) if '.' in arg else int(arg)


def _make_param(args: List[str], where: str) -> Param:
    if len(args) != len(PARAM_ARGS):
        raise DefError(f'{where}: SETTINGS_PARAM takes {len(PARAM_ARGS)} arguments, got {len(args)}')
    raw = dict(zip(PARAM_ARGS, args))
    key = _ident(raw['key'], where)
    where = f'{where} ({key})'
    typ = raw['type']
    if typ not in TYPES:
        raise DefError(f'{where}: unknown type {typ!r}; use one of {", ".join(TYPES)}')
    num = {k: _number(raw[k], where) for k in NUMBER_ARGS}
    txt = {k: _string(raw[k], where) for k in STRING_ARGS}
    p = Param(key=key, field=_ident(raw['field'], where), type=typ,
              lo=num['lo'], hi=num['hi'], default=num['default'],
              default_text=raw['default'], step=num['step'],
              step_fast=num['step_fast'], scale=num['scale'],
              oled=txt['oled'], web=txt['web'], unit=txt['unit'],
              doc=txt['doc'], tip=txt['tip'])
    if not p.lo <= p.default <= p.hi:
        raise DefError(f'{where}: need lo <= default <= hi ({p.lo}, {p.default}, {p.hi})')
    if typ in SWITCH_TYPES and (p.lo, p.hi) != (0, 1):
        raise DefError(f'{where}: {typ} entries are 0/1 switches; range must be 0..1')
    if typ != 'FLOAT' and any(isinstance(v, float) for v in (p.lo, p.hi, p.default)):
        raise DefError(f'{where}: integer setting needs integer lo/hi/default')
    if not p.oled or len(p.oled) > OLED_LABEL_MAX:
        raise DefError(f'{where}: OLED label must be 1..{OLED_LABEL_MAX} characters')
    if not p.web:
        raise DefError(f'{where}: web label is empty')
    if p.scale <= 0:
        raise DefError(f'{where}: scale must be positive')
    return p


def parse(text: str) -> List[Group]:
    body = _strip_preprocessor(_strip_comments(text))
    groups: List[Group] = []
    current = None
    keys, fields = set(), set()
    pos = 0
    for m in MACRO.finditer(body):
        stray = body[pos:m.start()].strip()
        if stray:
            raise DefError(f'line {_line(body, pos)}: unexpected text {stray[:40]!r}')
        args, pos = _split_args(body, m.end())
        where = f'line {_line(body, m.start())}'
        kind = m.group(1)
        if kind == 'SETTINGS_GROUP_BEGIN':
            if current:
                raise DefError(f'{where}: group {current.id} is still open')
            if len(args) != 3:
                raise DefError(f'{where}: SETTINGS_GROUP_BEGIN takes 3 arguments')
            current = Group(_ident(args[0], where), _string(args[1], where), _string(args[2], where))
        elif kind == 'SETTINGS_GROUP_END':
            if not current or args != [current.id]:
                raise DefError(f'{where}: SETTINGS_GROUP_END({", ".join(args)}) does not close '
                               f'{current.id if current else "any group"}')
            if not current.params:
                raise DefError(f'{where}: group {current.id} is empty')
            groups.append(current)
            current = None
        else:
            if not current:
                raise DefError(f'{where}: SETTINGS_PARAM outside a group')
            p = _make_param(args, where)
            if p.key in keys:
                raise DefError(f'{where}: duplicate key {p.key}')
            if p.field in fields:
                raise DefError(f'{where}: duplicate field {p.field}')
            keys.add(p.key)
            fields.add(p.field)
            current.params.append(p)
    stray = body[pos:].strip()
    if stray:
        raise DefError(f'line {_line(body, pos)}: unexpected text {stray[:40]!r}')
    if current:
        raise DefError(f'group {current.id} is not closed')
    if not groups:
        raise DefError('no settings groups found')
    return groups


def _js(value) -> str:
    return json.dumps(value, ensure_ascii=False, separators=(',', ':'))


def render_web(groups: List[Group]) -> str:
    """JS data block: SP=[[title,[[key,type,lo,hi,label,tooltip],...]],...]."""
    rows = []
    for g in groups:
        title = f'{g.icon} {g.name}'.strip()
        params = [[p.key, TYPES[p.type], p.lo, p.hi, p.web, p.tip] for p in g.params]
        rows.append([title, params])
    block = ('// Generated by tools/gen_settings.py from shared/settings_params.def; do not edit.\n'
             f'var SP={_js(rows)};\n')
    if ')rawliteral' in block:
        raise DefError('generated web block would end the raw string literal')
    return block


def _md(text: str) -> str:
    return text.replace('|', '\\|')


def _num_text(v: Number) -> str:
    return str(v)


def render_docs(groups: List[Group]) -> str:
    lines = ['| Key | Description | Default | Range | Unit |',
             '|-----|-------------|---------|-------|------|']
    for g in groups:
        for p in g.params:
            rng = '0/1' if p.type in SWITCH_TYPES else f'{_num_text(p.lo)}..{_num_text(p.hi)}'
            unit = p.unit or ('bool' if p.type == 'BOOL' else '')
            lines.append(f'| {p.key} | {_md(p.doc)} | {p.default_text} | {rng} | {_md(unit)} |')
    return '\n'.join(lines) + '\n'


def splice(text: str, begin: str, end: str, content: str) -> Tuple[str, bool]:
    """Replace the lines between the begin/end marker lines with content."""
    if text.count(begin) != 1 or text.count(end) != 1:
        raise DefError(f'expected exactly one {begin!r} and one {end!r}')
    begin_at, end_at = text.index(begin), text.index(end)
    if end_at < begin_at:
        raise DefError(f'{end!r} comes before {begin!r}')
    a = text.index('\n', begin_at) + 1
    b = text.rindex('\n', 0, end_at) + 1
    if b < a:
        raise DefError(f'{begin!r} and {end!r} must be on separate lines')
    new = text[:a] + content + text[b:]
    return new, new != text


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description='Generate settings tables from shared/settings_params.def')
    ap.add_argument('--check', action='store_true', help='fail if an output is out of date')
    args = ap.parse_args(argv)
    try:
        groups = parse(read(DEF_PATH))
        outputs = ((WEB_PATH, WEB_BEGIN, WEB_END, render_web(groups)),
                   (DOCS_PATH, DOCS_BEGIN, DOCS_END, render_docs(groups)))
        updates = []
        for path, begin, end, content in outputs:
            text, changed = splice(read(path), begin, end, content)
            if changed:
                updates.append((path, text))
        stale = [os.path.relpath(path, ROOT) for path, _ in updates]
        if not args.check:
            for path, text in updates:
                with open(path, 'w', encoding='utf-8') as f:
                    f.write(text)
    except (DefError, OSError) as e:
        print(f'gen_settings: {e}', file=sys.stderr)
        return 2
    if args.check and stale:
        print('gen_settings: out of date: ' + ', '.join(stale) +
              '\n  run: python3 tools/gen_settings.py', file=sys.stderr)
        return 1
    for path in stale:
        print(f'gen_settings: updated {path}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
