"""QR route selection (pure Python, no ROS). QR codes select the route only; they are NOT used for pose correction (2026-12-03).

The course has one or two decision QR boards. A board can carry one field (the old tags) or several fields:

  plain token      "LEFT", "go left", "TurnLeft", "RIGHT", "1", "2", "BRANCH_A", "BRANCH_B", "IGVC_BRANCH_RIGHT", "STRAIGHT", "<-"
  key=value list   "zone=1;route=LEFT;speed=0.3"   separators ; , | or a new line; ':' also works as the key separator
  JSON object      {"zone": 1, "route": "RIGHT", "note": "..."}

Fields read here (case-insensitive keys):
  route / path / branch / dir / direction / side / turn / go / way / move  -> 'LEFT', 'RIGHT' or 'STRAIGHT'
  zone / decision / board / id / dz                                        -> decision-zone number (int), None when absent
Every other field is kept in `extra` (key lower case, value string) for later use.

How a direction is found (dictionaries below, extend the frozensets to add words):
  1. The text is lower-cased and cut into tokens at every character that is not a letter, digit or combining mark (so Devanagari and
     Gujarati words survive). camelCase ("TurnLeft") and letter/digit joins ("left2") are cut too. Each Unicode arrow is its own token.
  2. A token is a direction when it is in LEFT_WORDS / RIGHT_WORDS / STRAIGHT_WORDS. A token with a glued prefix or suffix
     ("goleft", "LEFTTURN", "turnright") counts when what is left is a direction word. No raw substring search:
     BRIGHT, COPYRIGHT and LEFTOVER are not directions.
  3. Single letters and digits (l, r, s, c, a, b, f, 1, 2) count only when they are the WHOLE text or a WHOLE field value,
     never as a token inside longer free text. BRANCH_A / BRANCH_B (also glued) are the old tags.
  4. The next direction after not / no / dont / never / avoid is ignored (filler words like go, turn, the may sit between).
  5. One direction found: that side. None found, or two different ones ("left and right"): side None (ambiguous).

ARROW_LEFT / ARROW_RIGHT are traffic signs, never route tags: a text with the WORD token ARROW gives no route.
A Unicode arrow character IS a route direction.
Tests: this pure parser has 83 unit tests (tests/test_qr_route_dictionary.py, count at 2026-12-06). The decision-zone behaviour that uses it runs
in Gazebo in tools/validation/robust/s2c_decision_zone.py. NOT TESTED with printed QR boards on the real rover (the real rover has not run yet).
"""
import json
import re
import unicodedata
from dataclasses import dataclass, field
from typing import Dict, List, Optional

ROUTE_KEYS = ('route', 'path', 'branch', 'dir', 'direction', 'side', 'turn', 'go', 'way', 'move')
ZONE_KEYS = ('zone', 'decision', 'board', 'id', 'dz')

# Direction words (lower case, multi-letter or script words). Not added: 'port', 'starboard', 'west' etc. (other meanings),
# 'st' (street), 'f' / 'fw' style short forms inside free text.
LEFT_WORDS = frozenset({
    'left', 'lft', 'lt', 'leftward', 'leftwards', 'leftside',
    'baayen', 'bayen', 'baaye', 'baye', 'baen', 'dabe', 'dabi', 'daabe',
    'बाएं', 'बायें', 'बाएँ', 'બાએં',
    'ડાબે', 'ડાબી',
    '←', '⇐', '⬅', '◀', '↰', '⇦', '↶',
})
RIGHT_WORDS = frozenset({
    'right', 'rght', 'rt', 'rightward', 'rightwards', 'rightside',
    'daayen', 'dayen', 'daaye', 'daye', 'jamne', 'jamni', 'jamane',
    'दाएं', 'दायें', 'दाएँ',
    'જમણે', 'જમણી',
    '→', '⇒', '➡', '▶', '↱', '⇨', '↷',
})
STRAIGHT_WORDS = frozenset({
    'straight', 'strait', 'str', 'forward', 'fwd', 'ahead', 'straightahead', 'center', 'centre', 'middle', 'mid',
    'continue', 'through', 'seedha', 'sidha', 'seedhe', 'sidhe', 'sidhu', 'sidhaa',
    'सीधा', 'सीधे',
    'સીધા', 'સીધું', 'સીધુ',
    '↑', '⇑', '⬆', '▲', '⇧',
})
# Single letters / digits: only the WHOLE text or a WHOLE field value (and BRANCH_A / BRANCH_B).
LEFT_SINGLES = frozenset({'l', 'a', '1'})
RIGHT_SINGLES = frozenset({'r', 'b', '2'})
STRAIGHT_SINGLES = frozenset({'s', 'c', 'f'})
ARROWS = frozenset(w for w in LEFT_WORDS | RIGHT_WORDS | STRAIGHT_WORDS if len(w) == 1)
PREFIXES = ('go', 'turn', 'take', 'keep', 'branch', 'route', 'path', 'dir', 'direction', 'igvc', 'lane', 'move', 'head', 'drive',
            'please')
SUFFIXES = ('turn', 'side', 'lane', 'route', 'branch', 'wards', 'ward', 'way', 'path')
NEGATIONS = frozenset({'not', 'no', 'dont', 'never', 'avoid'})
# Words that may sit between a negation and its direction ("don't go right", "not to the left").
FILLERS = frozenset(PREFIXES) | {'to', 'the', 'towards', 'toward', 'at', 'a'}

_WORD_SIDE = {}
for _words, _side in ((LEFT_WORDS, 'LEFT'), (RIGHT_WORDS, 'RIGHT'), (STRAIGHT_WORDS, 'STRAIGHT')):
    for _w in _words:
        _WORD_SIDE[_w] = _side
_SINGLE_SIDE = {}
for _words, _side in ((LEFT_SINGLES, 'LEFT'), (RIGHT_SINGLES, 'RIGHT'), (STRAIGHT_SINGLES, 'STRAIGHT')):
    for _w in _words:
        _SINGLE_SIDE[_w] = _side
_BRANCH_TAG = {'a': 'LEFT', '1': 'LEFT', 'b': 'RIGHT', '2': 'RIGHT'}


@dataclass
class QrRoute:
    side: Optional[str] = None            # 'LEFT' | 'RIGHT' | 'STRAIGHT' | None (no route in the text, or two directions: ambiguous)
    zone: Optional[int] = None            # decision-zone number from the text, None when absent
    extra: Dict[str, str] = field(default_factory=dict)
    raw: str = ''


def _tokens(text: str) -> List[str]:
    """Lower-case tokens: cut at non letter/digit/mark characters, camelCase and letter/digit joins; each arrow is one token."""
    t = unicodedata.normalize('NFC', text).replace("'", '').replace('\u2019', '')
    t = re.sub(r'(?<=[a-z])(?=[A-Z])', ' ', t)
    out, cur, kind = [], '', ''
    for ch in t:
        if ch.lower() in ARROWS:
            k = 'a'
        elif unicodedata.category(ch)[0] in 'LM':
            k = 'w'
        elif unicodedata.category(ch)[0] == 'N':
            k = 'd'
        else:
            k = ''
        if k != kind or k == 'a':
            if cur:
                out.append(cur.lower())
            cur = ''
        kind = k
        if k:
            cur += ch
    if cur:
        out.append(cur.lower())
    return out


def _resolve(tok: str) -> Optional[str]:
    """Side of one token: a dictionary word, or a dictionary word with glued prefixes / suffixes ('goleft', 'leftturn')."""
    side = _WORD_SIDE.get(tok)
    if side:
        return side
    for p in PREFIXES:
        if tok.startswith(p) and len(tok) > len(p) + 1:
            side = _resolve(tok[len(p):])
            if side:
                return side
        if p == 'branch' and tok.startswith(p) and tok[len(p):] in _BRANCH_TAG:
            return _BRANCH_TAG[tok[len(p):]]
    for sfx in SUFFIXES:
        if tok.endswith(sfx) and len(tok) > len(sfx) + 1:
            side = _resolve(tok[:-len(sfx)])
            if side:
                return side
    return None


def _side_of_value(value: str) -> Optional[str]:
    """'LEFT' / 'RIGHT' / 'STRAIGHT' for one text or field value, None when it names no direction or two different ones."""
    v = value.strip().lower()
    if v in _SINGLE_SIDE:
        return _SINGLE_SIDE[v]
    tokens = _tokens(value)
    if 'arrow' in tokens:
        return None
    found = set()
    negated = False
    for i, tok in enumerate(tokens):
        if tok in NEGATIONS:
            negated = True
            continue
        side = _resolve(tok)
        if side is None and i >= 1 and tokens[i - 1] == 'branch' and tok in _BRANCH_TAG:
            side = _BRANCH_TAG[tok]
        if side:
            if not negated:
                found.add(side)
            negated = False
        elif tok not in FILLERS:
            negated = False
    return found.pop() if len(found) == 1 else None


def _to_int(value) -> Optional[int]:
    m = re.search(r'-?\d+', str(value))
    return int(m.group(0)) if m else None


def _fields(text: str) -> Optional[Dict[str, str]]:
    """Key/value fields of a JSON object or a key=value list; None when the text has no fields (a plain token)."""
    s = text.strip()
    if s.startswith('{'):
        try:
            obj = json.loads(s)
        except ValueError:
            obj = None
        if isinstance(obj, dict):
            return {str(k).strip().lower(): str(v).strip() for k, v in obj.items()}
    parts = [p for p in re.split(r'[;,|\n]+', s) if p.strip()]
    out = {}
    for p in parts:
        m = re.match(r'\s*([A-Za-z_][A-Za-z0-9_]*)\s*[=:]\s*(.*?)\s*$', p)
        if m:
            out[m.group(1).lower()] = m.group(2)
    return out or None


def parse_route(text: str) -> QrRoute:
    """Route side, zone number and extra fields of one decoded QR text."""
    r = QrRoute(raw=text or '')
    if not text or not text.strip():
        return r
    f = _fields(text)
    if f is None:
        r.side = _side_of_value(text)
        return r
    sides = set()
    for k, v in f.items():
        if k in ROUTE_KEYS:
            s = _side_of_value(v)
            if s:
                sides.add(s)
        elif k in ZONE_KEYS and r.zone is None:
            r.zone = _to_int(v)
        else:
            r.extra[k] = v
    if len(sides) == 1:
        r.side = sides.pop()
    return r


def route_applies(route: QrRoute, active_zone: int) -> bool:
    """True when this QR may select the route at decision zone `active_zone` (1-based): it names a side, and it names this zone or
    no zone (a board without a zone field applies to whichever decision zone comes next)."""
    return route.side is not None and (route.zone is None or route.zone == active_zone)
