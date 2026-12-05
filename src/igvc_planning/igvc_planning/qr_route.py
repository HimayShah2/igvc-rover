"""QR route selection (pure Python, no ROS). QR codes select the route only; they are NOT used for pose correction (2026-12-03).

The course has one or two decision QR boards. A board can carry one field (the old tags) or several fields:

  plain token      "LEFT", "RIGHT", "1", "2", "BRANCH_A", "BRANCH_B", "BRANCH_LEFT", "IGVC_BRANCH_RIGHT"
  key=value list   "zone=1;route=LEFT;speed=0.3"   separators ; , | or a new line; ':' also works as the key separator
  JSON object      {"zone": 1, "route": "RIGHT", "note": "..."}

Fields read here (case-insensitive keys):
  route / path / branch / dir / direction / side / turn   -> 'LEFT' or 'RIGHT'
  zone / decision / board / id / dz                       -> decision-zone number (int), None when absent
Every other field is kept in `extra` (key lower case, value string) for later use.

ARROW_LEFT / ARROW_RIGHT are traffic signs, never route tags: a text with an ARROW token gives no route.
NOT TESTED (2026-12-03, user: "dont test or commit this"): needs a run with multi-field QR boards.
"""
import json
import re
from dataclasses import dataclass, field
from typing import Dict, Optional

ROUTE_KEYS = ('route', 'path', 'branch', 'dir', 'direction', 'side', 'turn')
ZONE_KEYS = ('zone', 'decision', 'board', 'id', 'dz')
LEFT_WORDS = {'LEFT', 'L', '1', 'A', 'BRANCH_A', 'BRANCH_LEFT'}
RIGHT_WORDS = {'RIGHT', 'R', '2', 'B', 'BRANCH_B', 'BRANCH_RIGHT'}


@dataclass
class QrRoute:
    side: Optional[str] = None            # 'LEFT' | 'RIGHT' | None (no route in the text, or both sides: ambiguous)
    zone: Optional[int] = None            # decision-zone number from the text, None when absent
    extra: Dict[str, str] = field(default_factory=dict)
    raw: str = ''


def _side_of_value(value: str) -> Optional[str]:
    """'LEFT' / 'RIGHT' for one field value, None when it names neither or both."""
    v = value.strip().upper()
    if v in LEFT_WORDS:
        return 'LEFT'
    if v in RIGHT_WORDS:
        return 'RIGHT'
    return _side_of_tokens(v)


def _side_of_tokens(text: str) -> Optional[str]:
    """Whole-token search in free text (the old tag rule): LEFT / BRANCH_A / '1' vs RIGHT / BRANCH_B / '2'; ARROW = no route."""
    t = text.strip().upper()
    tokens = set(re.split(r'[^A-Z0-9]+', t)) - {''}
    if 'ARROW' in tokens:
        return None
    is_left = t == '1' or 'LEFT' in tokens or 'BRANCH_A' in t
    is_right = t == '2' or 'RIGHT' in tokens or 'BRANCH_B' in t
    if is_left == is_right:
        return None
    return 'LEFT' if is_left else 'RIGHT'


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
        r.side = _side_of_tokens(text)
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
