"""Where each value of a JSON text starts: its JSON pointer to its line.

Errors and previews name a route's pieces by JSON pointer (`/sectors/0/2`);
this finds the line an editor should jump to for one.
"""

from __future__ import annotations

import json
import re

_NUMBER = re.compile(r'-?(?:0|[1-9]\d*)(?:\.\d+)?(?:[eE][+-]?\d+)?')
_WORDS = ('true', 'false', 'null')


def _escape(token: str) -> str:
    return token.replace('~', '~0').replace('/', '~1')


def pointer_lines(text: str) -> dict[str, int]:
    """The 1-based line each value starts on, by JSON pointer ('' is the
    whole document).  Raises json.JSONDecodeError for text that is not JSON."""
    json.loads(text)  # report malformed text the usual way, with its line
    lines: dict[str, int] = {}
    starts = [0]
    starts.extend(index + 1 for index, char in enumerate(text) if char == '\n')

    def line_of(position: int) -> int:
        low, high = 0, len(starts) - 1
        while low < high:
            middle = (low + high + 1) // 2
            if starts[middle] <= position:
                low = middle
            else:
                high = middle - 1
        return low + 1

    decoder = json.JSONDecoder()
    position = 0

    def skip() -> None:
        nonlocal position
        while position < len(text) and text[position] in ' \t\r\n':
            position += 1

    def value(pointer: str) -> None:
        nonlocal position
        skip()
        lines[pointer] = line_of(position)
        char = text[position]
        if char == '{':
            position += 1
            skip()
            if text[position] == '}':
                position += 1
                return
            while True:
                skip()
                key, position = decoder.raw_decode(text, position)
                skip()
                position += 1  # ':'
                value(f'{pointer}/{_escape(key)}')
                skip()
                if text[position] == ',':
                    position += 1
                    continue
                position += 1  # '}'
                return
        if char == '[':
            position += 1
            skip()
            if text[position] == ']':
                position += 1
                return
            index = 0
            while True:
                value(f'{pointer}/{index}')
                index += 1
                skip()
                if text[position] == ',':
                    position += 1
                    continue
                position += 1  # ']'
                return
        if char == '"':
            _string, position = decoder.raw_decode(text, position)
            return
        for word in _WORDS:
            if text.startswith(word, position):
                position += len(word)
                return
        match = _NUMBER.match(text, position)
        position = match.end()

    value('')
    return lines


def pointer_value(document, pointer: str):
    """The value at a JSON pointer, or None when there is none."""
    node = document
    for raw in pointer.split('/')[1:] if pointer else ():
        token = raw.replace('~1', '/').replace('~0', '~')
        if isinstance(node, list):
            if not token.isdigit() or int(token) >= len(node):
                return None
            node = node[int(token)]
        elif isinstance(node, dict):
            if token not in node:
                return None
            node = node[token]
        else:
            return None
    return node
