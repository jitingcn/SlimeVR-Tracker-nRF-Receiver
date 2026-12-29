from pathlib import Path
import tempfile
import unittest

from c_extract import (console_sources, console_unit, esb_sources, extract_block, extract_declaration,
                       extract_define, extract_from_files, extract_function, extract_struct)


class ExtractBlockTests(unittest.TestCase):
    def test_literals_comments_and_unchanged_source(self):
        definition = 'static int f(void) { char c = \'}\'; const char *s = "\\\"{"; /* } */\n // {\n return c; }'
        source = '/* int f(void) {} */\n' + definition + '\nint other(void) { return 0; }'
        self.assertEqual(extract_block(source, r'^static int f\(void\)\s*\{'), definition)

    def test_struct_semicolon_with_comment(self):
        source = 'struct foo { int a; } /* trivia */;'
        self.assertEqual(extract_block(source, r'^struct foo\s*\{', semicolon=True), source)

    def test_missing_duplicate_unclosed_and_bad_selector(self):
        cases = [
            ('int x;', r'^int f\(void\)\s*\{'),
            ('int f(void) {}\nint f(void) {}', r'^int f\(void\)\s*\{'),
            ('int f(void) {', r'^int f\(void\)\s*\{'),
            ('int f(void) {}', r'^int f'),
            ('int f(void) { /*', r'^int f\(void\)\s*\{'),
            ('int f(void) { "unterminated', r'^int f\(void\)\s*\{'),
        ]
        for source, selector in cases:
            with self.subTest(source=source), self.assertRaises(ValueError):
                extract_block(source, selector)
        with self.assertRaises(ValueError):
            extract_block('struct foo { int a; }', r'^struct foo\s*\{', semicolon=True)


class ExtractFilesTests(unittest.TestCase):
    selector = r'^int f\(void\)\s*\{'
    definition = 'int f(void) { if (ready) { log("}"); } /* { */ return 1; }'

    def test_unique_definition_with_prototype_and_decoys(self):
        sources = {
            'esb.c': '/*\nint f(void) {}\n*/\nint f(void);',
            'esb_report.c': self.definition + '\nint other(void) {}',
            'esb_internal.h': 'int f(void);',
        }
        self.assertEqual(extract_from_files(sources, self.selector), self.definition)

    def test_duplicates_report_each_file_and_line(self):
        sources = {'esb.c': '\n' + self.definition, 'esb_report.c': '\n\n' + self.definition}
        with self.assertRaisesRegex(ValueError, r'found 2.*esb\.c:2.*esb_report\.c:3'):
            extract_from_files(sources, self.selector)
        with self.assertRaisesRegex(ValueError, r'found 2.*esb\.c:1.*esb\.c:2'):
            extract_function({'esb.c': self.definition + '\n' + self.definition}, 'f', optional=True)

    def test_missing_and_prototype_only(self):
        for source in ('int other(void) {}', 'int f(void);\nint other(void) {}'):
            with self.subTest(source=source), self.assertRaisesRegex(ValueError, r'found 0.*esb\.c'):
                extract_from_files({'esb.c': source}, self.selector)
            self.assertEqual(extract_function({'esb.c': source}, 'f', optional=True), '')

    def test_cannot_match_across_file_boundary(self):
        with self.assertRaisesRegex(ValueError, 'found 0'):
            extract_from_files({'a.c': 'int f(void)\n', 'b.c': '{ return 1; }'}, self.selector)
        with self.assertRaisesRegex(ValueError, r'a\.c:1.*Unclosed'):
            extract_from_files({'a.c': 'int f(void) {', 'b.c': '}'}, self.selector)

    def test_malformed_sibling_is_not_a_miss_even_after_a_match(self):
        for bad in ('/* unfinished', 'char c = \'x;', 'const char *s = "x', 'int other(void) {'):
            sources = {'ok.c': self.definition, 'bad.c': '\n' + bad}
            with self.subTest(bad=bad), self.assertRaisesRegex(ValueError, r'bad\.c:2.*Un'):
                extract_from_files(sources, self.selector)
            with self.assertRaisesRegex(ValueError, r'bad\.c:2'):
                extract_function(sources, 'absent', optional=True)

    def test_bad_selector_and_missing_struct_semicolon(self):
        for selector in (r'^int f', r'^int f.*?ready\) \{'):
            with self.subTest(selector=selector), self.assertRaisesRegex(ValueError, r'file\.c:1.*brace'):
                extract_from_files({'file.c': self.definition}, selector)
        with self.assertRaisesRegex(ValueError, r'internal\.h:2.*semicolon'):
            extract_struct({'internal.h': '\nstruct stats { int value; }'}, 'stats')

    def test_split_struct_and_attributed_function(self):
        shape = 'struct packet_stats { struct { int n; } nested; } /* ok */;'
        function = '__attribute__((noipa, optimize("Os")))\nstatic RELAY_RAMFUNC void\nfreeze(void) {}'
        sources = {'esb.c': 'struct packet_stats;\nvoid freeze(void);',
                   'esb_internal.h': shape, 'esb_clocks.c': function}
        self.assertEqual(extract_struct(sources, 'packet_stats'), shape)
        self.assertEqual(extract_function(sources, 'freeze'), function)

    def test_object_declarations_preserve_initializers_and_boundaries(self):
        objects = {
            'active': 'const struct settings *active = &defaults;',
            'counts': 'static uint32_t counts[4], total;',
            'table': 'static const int table[][2] = {\n {1, 2}, /* }; */ {3, 4},\n};',
            'stats': 'static struct { int x; struct { int n; } nested; } stats[2];',
            'layout': 'static struct layout layout = { .name = "};", .size = 2 };',
            'sample_t': 'typedef struct sample { char *s; } sample_t;',
        }
        sources = {'esb.c': 'extern int counts[4];\n/* static int active; */',
                   'esb_report.c': '\n'.join(objects.values()) + '\nstatic int unrelated;'}
        for name, expected in objects.items():
            with self.subTest(name=name):
                self.assertEqual(extract_declaration(sources, name), expected)

    def test_named_zephyr_macros(self):
        sem = 'static K_SEM_DEFINE(ready, 0, 1);'
        queue = 'K_MSGQ_DEFINE(records, sizeof(struct record),\n 16, 4);'
        sources = {'main.c': sem + '\nK_SEM_DEFINE(ready_extra, 0, 1);', 'worker.c': queue}
        self.assertEqual(extract_declaration(sources, 'ready'), sem)
        self.assertEqual(extract_declaration(sources, 'records'), queue)
        with self.assertRaisesRegex(ValueError, 'found 0'):
            extract_declaration(sources, 'record')

    def test_zephyr_message_queue_declarations(self):
        buf = ('static char __noinit __aligned(4)\n'
               '    _k_fifo_buf_lines[DEPTH * sizeof(struct line)];')
        queue = ('static STRUCT_SECTION_ITERABLE(k_msgq, lines) =\n'
                 '    Z_MSGQ_INITIALIZER(lines, _k_fifo_buf_lines,\n'
                 '                       sizeof(struct line), DEPTH);')
        pair = buf + '\n' + queue
        sources = {'console.c': f'/*\n{pair}\n*/\n' + pair.replace('lines', 'lines_extra') + '\n' + pair}
        for name, declaration in (('_k_fifo_buf_lines', buf), ('lines', queue)):
            with self.subTest(name=name):
                self.assertEqual(extract_declaration(sources, name), declaration)
                with self.assertRaisesRegex(ValueError, 'semicolon'):
                    bad = declaration[:-1] + '\nK_SEM_DEFINE(other, 0, 1);'
                    extract_declaration({'console.c': bad}, name, optional=True)

    def test_named_define_with_continuations(self):
        macro = '#define ADD(x) \\\n    ((x) + \\\n     1)'
        sources = {'a.c': '/*\n#define ADD(x) 2\n*/\n#define ADD_MAX 5',
                   'b.h': macro + '\n#define OTHER 7'}
        self.assertEqual(extract_define(sources, 'ADD'), macro)
        with self.assertRaisesRegex(ValueError, 'found 0'):
            extract_define(sources, 'AD')

    def test_optional_only_permits_absence(self):
        for helper, declaration in ((extract_declaration, 'static bool ready;'),
                                    (extract_declaration, 'K_SEM_DEFINE(ready, 0, 1);'),
                                    (extract_define, '#define ready 1')):
            with self.subTest(declaration=declaration):
                self.assertEqual(helper({'a.c': ''}, 'ready', optional=True), '')
                with self.assertRaisesRegex(ValueError, r'a\.c:1.*b\.c:2'):
                    helper({'a.c': declaration, 'b.c': '\n' + declaration}, 'ready', optional=True)
        for bad in ('static int ready', 'static int ready[] = {1, 2}\nstatic int next;',
                    'K_SEM_DEFINE(ready, 0, 1)'):
            with self.subTest(bad=bad), self.assertRaisesRegex(ValueError, r'a\.c:1.*semicolon'):
                extract_declaration({'a.c': bad}, 'ready', optional=True)


class EsbSourcesTests(unittest.TestCase):
    def setUp(self):
        self.root = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.connection = self.root / 'src/connection'
        self.connection.mkdir(parents=True)
        self.main = self.connection / 'esb.c'

    def test_required_core_and_optional_manifest_order(self):
        with self.assertRaises(FileNotFoundError):
            esb_sources(self.root)
        self.main.write_text('int core;')
        (self.connection / 'esb_unrelated.c').write_text('int core;')
        self.assertEqual(list(esb_sources(self.root)), [self.main])
        names = ['esb_report.c', 'esb_clocks.c', 'esb_internal.h']
        siblings = [self.connection / name for name in names]
        for path in reversed(siblings):
            path.write_text('')
        self.assertEqual(list(esb_sources(self.root)), [self.main, *siblings])
        self.assertEqual(esb_sources(self.main), esb_sources(self.root))
        override = self.connection / 'historical.c'
        override.write_text('int old;')
        self.assertEqual(esb_sources(override), {override: 'int old;'})

    def test_raw_alternative_conditions_share_one_body(self):
        self.main.write_text('int f(void) {}\nvoid g(void) {\n#if defined(CONFIG_RELAY)\n'
                             'if (relay) {\n#else\nif (native) {\n#endif\nwork();\n}\n}\n')
        self.assertEqual(extract_function(esb_sources(self.root), 'f'), 'int f(void) {}')
        for enabled, condition in ((True, 'relay'), (False, 'native')):
            body = extract_function(esb_sources(self.root, relay=enabled), 'g')
            self.assertIn(f'if ({condition})', body)
            self.assertTrue(body.endswith('work();\n}\n}'))

    def test_relay_selection_is_per_file_and_preserves_line_numbers(self):
        self.main.write_text('#if defined(CONFIG_RELAY)\nint f(void) { return 1; }\n#endif\n')
        report = self.connection / 'esb_report.c'
        report.write_text('#if !defined(CONFIG_RELAY)\nint f(void) { return 0; }\n#endif\n')
        with self.assertRaisesRegex(ValueError, r'esb\.c:2.*esb_report\.c:2'):
            extract_function(esb_sources(self.root), 'f')
        for relay in (True, False):
            with self.subTest(relay=relay):
                sources = esb_sources(self.main, relay=relay)
                self.assertEqual(extract_function(sources, 'f'), f'int f(void) {{ return {int(relay)}; }}')
        with self.assertRaisesRegex(ValueError, 'found 2'):
            extract_function([self.main, report], 'f')


class ConsoleSourcesTests(unittest.TestCase):
    def test_manifest_and_split_definition(self):
        root = Path(self.enterContext(tempfile.TemporaryDirectory()))
        src = root / 'src'
        src.mkdir()
        main = src / 'console.c'
        commands = src / 'console_commands.c'
        header = src / 'console_internal.h'
        override = src / 'historical.c'
        dispatch = 'void console_dispatch_line(char *line) { if (*line) run(line); }'
        override.write_text(dispatch)
        with self.assertRaises(FileNotFoundError):
            console_sources(root)
        main.write_text('/*\n' + dispatch + '\n*/\n')
        self.assertEqual(list(console_sources(root)), [main])
        header.write_text('void console_dispatch_line(char *line);')
        commands.write_text('#if defined(CONFIG_RELAY)\n' + dispatch + '\n#endif\n')
        self.assertEqual(list(console_sources(root)), [main, commands, header])
        self.assertEqual(console_sources(override), {override: dispatch})
        sources = console_sources(main, relay=True)
        self.assertEqual(extract_function(sources, 'console_dispatch_line'), dispatch)
        with self.assertRaisesRegex(ValueError, 'found 0'):
            extract_function(console_sources(root, relay=False), 'console_dispatch_line')
        main.write_text(dispatch)
        with self.assertRaisesRegex(ValueError, r'console\.c:1.*console_commands\.c:2'):
            extract_function(console_sources(root), 'console_dispatch_line')

    def test_unit_requires_one_exact_filename(self):
        sources = {'other_console.c': '', 'a/console.c': 'int a;', 'b/console.c': 'int b;'}
        with self.assertRaisesRegex(ValueError, r'found 2.*a/console\.c.*b/console\.c'):
            console_unit(sources, 'console.c')
        with self.assertRaisesRegex(ValueError, 'found 0'):
            console_unit(sources, 'console_commands.c')

    def test_unit_preserves_directives_declarations_and_worker(self):
        body = ('/*\n#include "comment.h"\n*/\n'
                'const char *text = "continued\\\n#include <literal.h>";\n'
                '#if ENABLED\n#define DEPTH 4\n'
                'static char __noinit __aligned(4)\n    buf[DEPTH];\n'
                'static STRUCT_SECTION_ITERABLE(k_msgq, queue) =\n'
                '    Z_MSGQ_INITIALIZER(queue, buf, 1, DEPTH);\n'
                'static void\nconsole_thread(void) { for (;;) { take(); } }\n#endif\n')
        sources = {'src/console.c': '#include "console.h"\n# include <device.h>\n' + body,
                   'src/console_commands.c': 'void run(void) {}'}
        self.assertEqual(console_unit(sources, 'console.c'), '\n\n' + body)


if __name__ == '__main__':
    unittest.main()
