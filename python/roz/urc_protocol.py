"""Check packets against the URC protocol (urc_protocol.schema.json, next to this file).

The schema is the one definition of every packet between a URC and a robot. urc-large/protocol
holds the original of both files; Roz keeps identical copies in python/roz/ (change the
original, then copy both). Standard library only, so it runs on the Pi and in the simulator.
It understands the parts of JSON Schema the file uses: $ref, type, const, enum, properties,
required, additionalProperties, items, prefixItems, minItems, maxItems, minimum, maximum,
pattern, anyOf.

    from urc_protocol import check
    check({'type': 'TORQUE', 'on': True})        # [] if it's right, else what's wrong
    check(packet, 'to_urc')                      # and that it goes that way

    python3 urc_protocol.py examples             # every message's examples are valid
    python3 urc_protocol.py check '{"type": "HELLO"}' ...
    python3 urc_protocol.py log FILE             # every packet in a log (the URC's, the sim's)
    python3 urc_protocol.py docs [FILE]          # the Markdown reference (docs/protocol.md)
"""

import json
import os
import re
import sys

SCHEMA_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'urc_protocol.schema.json')
DIRECTIONS = ('to_robot', 'to_urc')

_schema = None


def schema():
    global _schema
    if _schema is None:
        with open(SCHEMA_FILE) as f:
            _schema = json.load(f)
    return _schema


def messages(direction=None):
    """The messages' names (their type; telemetry has none), in the file's order."""
    return [name for name, d in schema()['$defs'].items()
            if 'x-direction' in d and (direction is None or d['x-direction'] == direction)]


def definition(name):
    return schema()['$defs'][name]


def message_name(packet):
    """Which message a packet is: its type, or telemetry if it has none. None if unknown."""
    kind = packet.get('type') if isinstance(packet, dict) else None
    if kind is None:
        return 'telemetry'
    if isinstance(kind, str) and 'x-direction' in schema()['$defs'].get(kind, {}):
        return kind
    return None


def check(packet, direction=None):
    """What's wrong with `packet`, as a list of messages; empty if it matches the protocol."""
    if not isinstance(packet, dict):
        return ['not a JSON object']
    name = message_name(packet)
    if name is None:
        return ['unknown type {!r}'.format(packet.get('type'))]
    d = definition(name)
    errors = []
    if direction is not None and d['x-direction'] != direction:
        errors.append('{} goes {}, not {}'.format(name, d['x-direction'], direction))
    _validate(packet, d, name, errors)
    return errors


# -- validation --------------------------------------------------------------------------------

def _resolve(s):
    while '$ref' in s:
        ref = s['$ref']
        if not ref.startswith('#/$defs/'):
            raise ValueError('unsupported $ref ' + ref)
        base = {k: v for k, v in s.items() if k != '$ref'}   # e.g. a description beside the $ref
        s = dict(schema()['$defs'][ref[len('#/$defs/'):]], **base)
    return s


def _is(value, kind):
    if kind == 'integer':
        return isinstance(value, int) and not isinstance(value, bool)
    if kind == 'number':
        return isinstance(value, (int, float)) and not isinstance(value, bool)
    return isinstance(value, {'string': str, 'boolean': bool, 'object': dict, 'array': list,
                              'null': type(None)}[kind])


def _validate(value, s, path, errors):
    s = _resolve(s)
    if 'anyOf' in s:
        if not any(not _collect(value, sub, path) for sub in s['anyOf']):
            errors.append('{}: matches none of its forms'.format(path))
        return
    kinds = s.get('type')
    if kinds is not None:
        kinds = kinds if isinstance(kinds, list) else [kinds]
        if not any(_is(value, k) for k in kinds):
            errors.append('{}: {!r} is not {}'.format(path, value, ' or '.join(kinds)))
            return
    if 'const' in s and value != s['const']:
        errors.append('{}: {!r} is not {!r}'.format(path, value, s['const']))
    if 'enum' in s and value not in s['enum']:
        errors.append('{}: {!r} is not one of {}'.format(path, value, s['enum']))
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        if 'minimum' in s and value < s['minimum']:
            errors.append('{}: {} is below {}'.format(path, value, s['minimum']))
        if 'maximum' in s and value > s['maximum']:
            errors.append('{}: {} is above {}'.format(path, value, s['maximum']))
    if isinstance(value, str) and 'pattern' in s and not re.search(s['pattern'], value):
        errors.append('{}: {!r} does not match {}'.format(path, value, s['pattern']))
    if isinstance(value, list):
        if 'minItems' in s and len(value) < s['minItems']:
            errors.append('{}: {} items, fewer than {}'.format(path, len(value), s['minItems']))
        if 'maxItems' in s and len(value) > s['maxItems']:
            errors.append('{}: {} items, more than {}'.format(path, len(value), s['maxItems']))
        prefix = s.get('prefixItems', [])
        for i, item in enumerate(value):
            sub = prefix[i] if i < len(prefix) else s.get('items')
            if sub is not None:
                _validate(item, sub, '{}[{}]'.format(path, i), errors)
    if isinstance(value, dict):
        props = s.get('properties', {})
        for key in s.get('required', []):
            if key not in value:
                errors.append('{}: no {}'.format(path, key))
        for key, item in value.items():
            if key in props:
                _validate(item, props[key], '{}.{}'.format(path, key), errors)
            elif s.get('additionalProperties') is False:
                errors.append('{}: unexpected key {!r}'.format(path, key))


def _collect(value, s, path):
    errors = []
    _validate(value, s, path, errors)
    return errors


# -- logs ---------------------------------------------------------------------------------------

def packets_in(lines):
    """(line number, direction or None, packet) for each JSON object found in log lines: the
    URC's "-> ROZ {...}" (to the robot), the simulator's "-> {...}" (to the URC) and "<- {...}"
    (to the robot), the dev console's "rx ROZ {...}" (to the URC)."""
    decoder = json.JSONDecoder()
    for n, line in enumerate(lines, 1):
        start = line.find('{')
        if start < 0:
            continue
        try:
            packet, _ = decoder.raw_decode(line[start:])
        except ValueError:
            continue
        head = line[:start]
        if re.search(r'link: -> \S+\s*$', head) or re.search(r'(^|\s)<-\s*$', head):
            direction = 'to_robot'      # the URC sending, or the simulator receiving
        elif re.search(r'(^|\s)->\s*$', head) or re.search(r'\brx\s+\S+\s*$', head):
            direction = 'to_urc'        # the simulator sending, or the dev console injecting
        else:
            direction = None
        yield n, direction, packet


# -- docs ---------------------------------------------------------------------------------------

def _type_text(s):
    s = _resolve(s)
    if 'const' in s:
        return '`{}`'.format(json.dumps(s['const']))
    if 'enum' in s:
        return ' / '.join('`{}`'.format(json.dumps(v)) for v in s['enum'])
    kinds = s.get('type', 'any')
    kinds = kinds if isinstance(kinds, list) else [kinds]
    text = ' or '.join(kinds)
    if 'array' in kinds:
        item = s.get('items') or (s.get('prefixItems') or [None])[0]
        n = s.get('minItems')
        size = '[{}]'.format(n) if n is not None and n == s.get('maxItems') else '[]'
        base = _type_text(item).strip('`') if item else 'any'
        text = base.split(' ')[0] + size + base[len(base.split(' ')[0]):]   # number[5] 0..
    lo, hi = s.get('minimum'), s.get('maximum')
    if lo is not None or hi is not None:
        text += ' {}..{}'.format('' if lo is None else lo, '' if hi is None else hi)
    return text


def docs():
    """The protocol as Markdown."""
    sc = schema()
    out = ['# URC protocol', '',
           '*Generated from `protocol/urc_protocol.schema.json` by `python3 protocol/urc_protocol.py docs`:'
           ' change the schema, not this file.*', '',
           sc['description'], '',
           'Packets longer than ESP-NOW\'s 250 bytes (up to about 3.9 KB) go as fragments'
           ' (`components/comms/include/comms/fragment.h`, `peer/frag.py`).', '']
    for key in ('urc', 'to'):
        out.append('- `{}`: {}'.format(key, sc['$defs'][key]['description']))
    out.append('')
    groups = []
    for name in messages():
        g = definition(name)['x-group']
        if g not in groups:
            groups.append(g)
    for g in groups:
        out += ['## ' + g, '']
        for name in messages():
            d = definition(name)
            if d['x-group'] != g:
                continue
            arrow = 'URC → robot' if d['x-direction'] == 'to_robot' else 'robot → URC'
            out += ['### {} ({})'.format(name if name != 'telemetry' else 'telemetry (no type)', arrow), '',
                    d['description'], '']
            rows = [(k, v) for k, v in d.get('properties', {}).items() if k not in ('type', 'urc', 'to')]
            if rows:
                required = set(d.get('required', []))
                out += ['| key | type | required | meaning |', '|---|---|---|---|']
                for k, v in rows:
                    desc = _resolve(v).get('description', '').replace('|', '\\|')
                    out.append('| `{}` | {} | {} | {} |'.format(k, _type_text(v), 'yes' if k in required else '', desc))
                out.append('')
            for ex in d.get('examples', []):
                out += ['```json', json.dumps(ex), '```', '']
    return '\n'.join(out).rstrip() + '\n'


# -- command line --------------------------------------------------------------------------------

def _report(where, errors):
    for e in errors:
        print('{}: {}'.format(where, e))
    return bool(errors)


def main(argv):
    if not argv or argv[0] in ('-h', '--help'):
        print(__doc__)
        return 0
    cmd, args = argv[0], argv[1:]
    bad = False
    if cmd == 'examples':
        count = 0
        for name in messages():
            for ex in definition(name).get('examples', []):
                count += 1
                bad |= _report(name, check(ex, definition(name)['x-direction']))
            if not definition(name).get('examples'):
                bad |= _report(name, ['no example'])
        print('{} examples, {} messages: {}'.format(count, len(messages()), 'FAILED' if bad else 'all valid'))
    elif cmd == 'check':
        for text in args:
            bad |= _report(text[:60], check(json.loads(text)))
        if not bad:
            print('ok')
    elif cmd == 'log':
        with open(args[0], errors='replace') as f:
            seen = 0
            for n, direction, packet in packets_in(f):
                seen += 1
                bad |= _report('{}:{}'.format(args[0], n), check(packet, direction))
        print('{} packets: {}'.format(seen, 'some off the protocol' if bad else 'all match'))
    elif cmd == 'docs':
        text = docs()
        if args:
            with open(args[0], 'w') as f:
                f.write(text)
        else:
            sys.stdout.write(text)
    else:
        print('unknown command {!r}; try --help'.format(cmd))
        return 2
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
