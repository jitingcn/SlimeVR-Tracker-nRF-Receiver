"""Fail-closed lexical C block extraction shared by receiver host fixtures."""
from functools import lru_cache
from pathlib import Path
import re


def _code_mask(source):
    """Hide comments/literals while preserving offsets and newlines."""
    masked = list(source)
    i = 0
    while i < len(source):
        start = i
        if source.startswith("/*", i):
            end = source.find("*/", i + 2)
            if end < 0:
                raise ValueError(f"Unterminated C comment at offset {start}")
            i = end + 2
        elif source.startswith("//", i):
            i += 2
            while i < len(source):
                if source.startswith("\\\r\n", i):
                    i += 3
                elif source.startswith("\\\n", i):
                    i += 2
                elif source[i] in "\r\n":
                    break
                else:
                    i += 1
        elif source[i] in "\"'":
            quote = source[i]
            i += 1
            while i < len(source):
                if source[i] == quote:
                    i += 1
                    break
                if source[i] in "\r\n":
                    raise ValueError(f"Unterminated C literal at offset {start}")
                if source[i] == "\\":
                    i += 3 if source.startswith("\\\r\n", i) else 2
                else:
                    i += 1
            else:
                raise ValueError(f"Unterminated C literal at offset {start}")
        else:
            i += 1
            continue
        for offset in range(start, i):
            if source[offset] not in "\r\n":
                masked[offset] = " "
    return "".join(masked)


def extract_block(source, pattern, semicolon=False):
    """Return an unchanged unique regex-selected balanced block.

    The selector must include and end at the opening brace. Duplicate
    conditional definitions are ambiguous; no preprocessing is performed.
    """
    code = _code_mask(source)
    matches = list(re.finditer(pattern, code, re.MULTILINE))
    if len(matches) != 1:
        raise ValueError(f"Expected one C construct, found {len(matches)}: {pattern}")
    match = matches[0]
    opening = match.end() - 1
    if opening < match.start() or code[opening] != "{" or "{" in code[match.start():opening]:
        raise ValueError(f"Selector must end at the first opening brace: {pattern}")
    depth = 0
    for end in range(opening, len(code)):
        if code[end] == "{":
            depth += 1
        elif code[end] == "}":
            depth -= 1
            if depth == 0:
                end += 1
                if semicolon:
                    while end < len(code) and code[end].isspace():
                        end += 1
                    if end == len(code) or code[end] != ";":
                        raise ValueError(f"Missing C construct semicolon: {pattern}")
                    end += 1
                return source[match.start():end]
    raise ValueError(f"Unclosed C construct: {pattern}")


def _manifest(root, entry, siblings, relay):
    root = Path(root)
    main = root / entry if root.is_dir() else root
    paths = [main]
    if main.name == Path(entry).name:
        for name in siblings:
            sibling = main.with_name(name)
            if sibling.is_file():
                paths.append(sibling)
    sources = {path: path.read_text() for path in paths}
    if relay is not None:
        from relay_config import select_relay

        for path, source in sources.items():
            sources[path] = select_relay(source, enabled=relay)
    return sources


def esb_sources(root, *, relay=None):
    """Read the Receiver ESB manifest, or a --source file and its own siblings."""
    return _manifest(root, "src/connection/esb.c",
                     ("esb_report.c", "esb_clocks.c", "esb_internal.h"), relay)


def console_sources(root, *, relay=None):
    """Read the console manifest from one receiver tree or an explicit source file."""
    return _manifest(root, "src/console.c", ("console_commands.c", "console_internal.h"), relay)


def console_unit(sources, name):
    """Keep the production translation unit, with includes supplied by the fixture."""
    matches = [path for path in sources if Path(path).name == name]
    if len(matches) != 1:
        where = ", ".join(map(str, matches or sources))
        raise ValueError(f"Expected one {name}, found {len(matches)} in {where}")
    source = sources[matches[0]]
    parts = []
    start = 0
    for include in re.finditer(r"^[ \t]*(#[ \t]*include\b[^\n]*)", _code_mask(source), re.MULTILINE):
        parts.append(source[start:include.start(1)])
        start = include.end()
    parts.append(source[start:])
    return "".join(parts)


def _brace_ends(code):
    stack = []
    ends = {}
    for brace in re.finditer(r"[{}]", code):
        if brace[0] == "{":
            stack.append(brace.start())
        elif stack:
            ends[stack.pop()] = brace.end()
        else:
            raise ValueError(f"Unexpected closing brace at offset {brace.start()}")
    return ends, stack


@lru_cache(maxsize=16)
def _scan(source):
    """Index a fixture's many lookups against the same masked file."""
    code = _code_mask(source)
    ends, unclosed = _brace_ends(code)
    if unclosed:
        # In raw ESB, alternative CONFIG_RELAY conditions can share a closing brace.
        if "CONFIG_RELAY" in code:
            from relay_config import select_relay

            if all(not _brace_ends(select_relay(code, enabled))[1] for enabled in (True, False)):
                return code, ends
        raise ValueError(f"Unclosed C construct at offset {unclosed[-1]}")
    return code, ends


def _location(path, source, offset):
    line = source.count("\n", 0, offset) + 1
    return f"{path}:{line}"


def _unique(sources, label, spans, optional=False):
    if isinstance(sources, str):
        files = [("<source>", sources)]
    elif hasattr(sources, "items"):
        files = sources.items()
    else:
        files = ((path, Path(path).read_text()) for path in sources)

    searched = []
    matches = []
    for path, source in files:
        searched.append(path)
        try:
            code, ends = _scan(source)
            for start, end in spans(code, ends):
                matches.append((path, source, start, end))
        except ValueError as error:
            message, _, offset = str(error).rpartition(" at offset ")
            if not offset.isdecimal():
                raise
            where = _location(path, source, int(offset))
            raise ValueError(f"{where}: {message} ({label})") from error

    if not matches and optional:
        return ""
    if len(matches) != 1:
        locations = [_location(path, text, start) for path, text, start, _ in matches]
        where = ", ".join(locations or map(str, searched))
        raise ValueError(f"Expected one {label}, found {len(matches)} in {where}")
    _, source, start, end = matches[0]
    return source[start:end]


def _block_end(ends, opening):
    if opening not in ends:
        raise ValueError(f"Unclosed C construct at offset {opening}")
    return ends[opening]


def _semicolon(code, end):
    match = re.compile(r"\s*;").match(code, end)
    if not match:
        raise ValueError(f"Missing C construct semicolon at offset {end}")
    return match.end()


def _blocks(pattern, semicolon=False):
    def blocks(code, ends):
        for match in re.finditer(pattern, code, re.MULTILINE):
            opening = match.end() - 1
            if opening < match.start() or code.find("{", match.start(), match.end()) != opening:
                raise ValueError(f"Selector must end at the first opening brace at offset {match.start()}")
            end = _block_end(ends, opening)
            yield match.start(), _semicolon(code, end) if semicolon else end

    return blocks


def extract_from_files(sources, pattern, semicolon=False):
    """Select one balanced block across a path-to-text mapping or iterable of paths."""
    return _unique(sources, f"C construct matching {pattern}", _blocks(pattern, semicolon))


def extract_function(sources, name, *, optional=False):
    """Select a definition, ignoring prototypes and preserving function attributes."""
    pattern = (r"^(?:[A-Za-z_]\w*\s+|__attribute__\s*\(\([^\n;{}]*\)\)\s+)+"
               rf"\**{re.escape(name)}\s*\([^;{{}}]*\)\s*\{{")
    return _unique(sources, f"definition of {name}", _blocks(pattern), optional)


def extract_struct(sources, name):
    return extract_from_files(sources, rf"^struct\s+{re.escape(name)}\s*\{{", semicolon=True)


def extract_define(sources, name, *, optional=False):
    def definitions(code, ends):
        pattern = rf"^[ \t]*#[ \t]*define[ \t]+{re.escape(name)}\b(?:[^\n]*\\\n)*[^\n]*"
        for match in re.finditer(pattern, code, re.MULTILINE):
            yield match.span()

    return _unique(sources, f"#define {name}", definitions, optional)


def extract_declaration(sources, name, *, optional=False):
    """Select a file-scope object (first declarator) or a named Zephyr instance."""
    ident = re.escape(name) + r"\b"
    pattern = re.compile(
        rf"^(?:(?!extern\b|typedef\b)(?:[A-Za-z_]\w*[ \t]+)+(?:\*[ \t]*)*{ident}(?=[ \t]*(?:[;=,\[]|$))"
        rf"|static\s+char\s+__noinit\s+__aligned\s*\(\s*\d+\s*\)\s+{ident}(?=\s*\[)"
        rf"|(?P<macro>(?:static[ \t]+)?\w+_DEFINE\s*\(\s*{ident}(?=\s*[,)])"
        rf"|static\s+STRUCT_SECTION_ITERABLE\s*\(\s*k_msgq\s*,\s*{ident}\s*\)\s*="
        r"\s*Z_MSGQ_INITIALIZER\s*\()"
        r"|(?P<aggregate>(?:(?:static|const|typedef)[ \t]+)*(?:struct|union)(?:[ \t]+\w+)?\s*\{))",
        re.MULTILINE)
    instance = re.compile(rf"\s*{ident}")
    tail = re.compile(r"(?:\s*\[[^;{}\]]*\])*\s*(?:[,=]\s*[^;{}\n]*)?")
    delimiters = re.compile(r"[();{}]")

    def declarations(code, ends):
        for match in pattern.finditer(code):
            end = match.end()
            if match["aggregate"]:
                obj = instance.match(code, _block_end(ends, end - 1))
                if not obj:
                    continue
                end = obj.end()
            if match["macro"]:
                depth = 1
                for token in delimiters.finditer(code, end):
                    if token[0] in ";{}":
                        break
                    depth += 1 if token[0] == "(" else -1
                    if not depth:
                        end = token.end()
                        break
                if depth:
                    raise ValueError(f"Unclosed Zephyr declaration at offset {end}")
            else:
                end = tail.match(code, end).end()
                if code.startswith("{", end):
                    end = _block_end(ends, end)
            yield match.start(), _semicolon(code, end)

    return _unique(sources, f"declaration of {name}", declarations, optional)
