#!/usr/bin/env python3
"""Unit tests for tools/gen_settings.py (run: python3 tools/test_gen_settings.py)."""
import json
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gen_settings as gs  # noqa: E402

GOOD = r'''
/* header comment with SETTINGS_PARAM(NOT, a, real, entry) inside */
#ifndef SETTINGS_PARAM
#error "x"
#endif
SETTINGS_GROUP_BEGIN(OBST, "Obstacles", "!")
// line comment
SETTINGS_PARAM(FOD, front, INT, 10, 2000, 800, 10, 100, 1,
	"Front Obs", "Front Obstacle", "cm×10",
	"Threshold (front), with \"quotes\"",
	"Порог (см×10), с запятой")
SETTINGS_PARAM(WDM, wheel, FLOAT, 0.01, 1, 0.060, 1, 10, 1000,
	"Wheel mm", "Wheel Diam", "m", "Wheel diameter", "")
SETTINGS_GROUP_END(OBST)
SETTINGS_GROUP_BEGIN(HW, "Hardware", "?")
SETTINGS_PARAM(RCW, race_cw, BOOL, 0, 1, 1, 1, 1, 1, "Race CW", "Race CW", "", "Race dir", "")
SETTINGS_PARAM(WDT, mode, U8, 0, 1, 0, 1, 1, 1, "Det Mode", "Wrong Detect", "enum", "Mode", "")
SETTINGS_GROUP_END(HW)
#undef SETTINGS_PARAM
'''


def param_line(key='K1', field='f1', typ='INT', lo='0', hi='10', de='5', oled='"Lbl"'):
    return (f'SETTINGS_PARAM({key}, {field}, {typ}, {lo}, {hi}, {de}, 1, 1, 1, '
            f'{oled}, "Web", "", "Doc", "")\n')


def wrap(*params):
    return 'SETTINGS_GROUP_BEGIN(G, "G", "")\n' + ''.join(params) + 'SETTINGS_GROUP_END(G)\n'


class ParseTest(unittest.TestCase):
    def test_parses_groups_params_strings_and_numbers(self):
        groups = gs.parse(GOOD)
        self.assertEqual([g.name for g in groups], ['Obstacles', 'Hardware'])
        self.assertEqual([g.icon for g in groups], ['!', '?'])
        fod, wdm = groups[0].params
        self.assertEqual((fod.key, fod.field, fod.type), ('FOD', 'front', 'INT'))
        self.assertEqual((fod.lo, fod.hi, fod.default), (10, 2000, 800))
        self.assertEqual(fod.doc, 'Threshold (front), with "quotes"')
        self.assertEqual(fod.tip, 'Порог (см×10), с запятой')
        self.assertEqual(fod.unit, 'cm×10')
        self.assertEqual(wdm.lo, 0.01)
        self.assertEqual(wdm.default_text, '0.060')
        self.assertEqual([p.type for p in groups[1].params], ['BOOL', 'U8'])

    def test_rejects_bad_tables(self):
        bad = {
            'duplicate key': wrap(param_line(), param_line(field='f2')),
            'duplicate field': wrap(param_line(), param_line(key='K2')),
            'unknown type': wrap(param_line(typ='LONG')),
            'default out of range': wrap(param_line(de='11')),
            'inverted range': wrap(param_line(lo='10', hi='0', de='5')),
            'macro instead of number': wrap(param_line(hi='MAX_RANGE')),
            'f suffix': wrap(param_line(typ='FLOAT', lo='0.5f')),
            'bool range': wrap(param_line(typ='BOOL', lo='0', hi='2', de='1')),
            'oled label too wide': wrap(param_line(oled='"Much Too Wide"')),
            'param outside group': param_line(),
            'unclosed group': 'SETTINGS_GROUP_BEGIN(G, "G", "")\n' + param_line(),
            'mismatched end': 'SETTINGS_GROUP_BEGIN(G, "G", "")\nSETTINGS_GROUP_END(H)\n',
            'missing argument': wrap('SETTINGS_PARAM(K1, f1, INT, 0, 10, 5)\n'),
            'unterminated string': wrap('SETTINGS_PARAM(K1, f1, INT, 0, 10, 5, 1, 1, 1, "x)\n'),
            'string concatenation': wrap(param_line(oled='"a" "b"')),
            'empty group': 'SETTINGS_GROUP_BEGIN(G, "G", "")\nSETTINGS_GROUP_END(G)\n',
        }
        for name, text in bad.items():
            with self.subTest(name), self.assertRaises(gs.DefError):
                gs.parse(text)

    def test_real_table_parses(self):
        groups = gs.parse(gs.read(gs.DEF_PATH))
        keys = [p.key for g in groups for p in g.params]
        self.assertEqual(len(keys), 50)
        self.assertEqual(keys[0], 'FOD')


class RenderTest(unittest.TestCase):
    def setUp(self):
        self.groups = gs.parse(GOOD)

    def test_web_block_is_valid_js_data(self):
        block = gs.render_web(self.groups)
        self.assertIn('settings_params.def', block)
        line = next(l for l in block.splitlines() if l.startswith('var SP='))
        data = json.loads(line[len('var SP='):].rstrip(';'))
        self.assertEqual(data[0][0], '! Obstacles')
        self.assertEqual(data[0][1][0], ['FOD', 'i', 10, 2000, 'Front Obstacle',
                                         'Порог (см×10), с запятой'])
        self.assertEqual(data[0][1][1][1:4], ['f', 0.01, 1])
        self.assertEqual([p[1] for p in data[1][1]], ['b', 'e'])
        self.assertNotIn(')rawliteral', block)

    def test_docs_table(self):
        table = gs.render_docs(self.groups)
        lines = table.splitlines()
        self.assertTrue(lines[0].startswith('| Key | Description | Default | Range | Unit |'))
        self.assertIn('| FOD | Threshold (front), with "quotes" | 800 | 10..2000 | cm×10 |', lines)
        self.assertIn('| WDM | Wheel diameter | 0.060 | 0.01..1 | m |', lines)
        self.assertIn('| RCW | Race dir | 1 | 0/1 | bool |', lines)

    def test_docs_escape_pipes(self):
        groups = gs.parse(wrap('SETTINGS_PARAM(K1, f1, INT, 0, 10, 5, 1, 1, 1, '
                               '"L", "W", "", "a | b", "")\n'))
        self.assertIn('a \\| b', gs.render_docs(groups))


class SpliceTest(unittest.TestCase):
    def test_replaces_between_markers_and_reports_change(self):
        text = 'head\n<!-- b -->\nold\n<!-- e -->\ntail\n'
        new, changed = gs.splice(text, '<!-- b -->', '<!-- e -->', 'fresh\n')
        self.assertEqual(new, 'head\n<!-- b -->\nfresh\n<!-- e -->\ntail\n')
        self.assertTrue(changed)
        again, changed = gs.splice(new, '<!-- b -->', '<!-- e -->', 'fresh\n')
        self.assertEqual(again, new)
        self.assertFalse(changed)

    def test_missing_or_repeated_markers_fail(self):
        for text in ('no markers\n', '<!-- b -->\n<!-- b -->\n<!-- e -->\n',
                     '<!-- e -->\n<!-- b -->\n'):
            with self.subTest(text), self.assertRaises(gs.DefError):
                gs.splice(text, '<!-- b -->', '<!-- e -->', 'x\n')


if __name__ == '__main__':
    unittest.main()
