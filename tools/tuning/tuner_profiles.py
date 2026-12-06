"""Profile files of the IGVC tuning GUI (pure Python: no Qt, no rclpy).

A profile is a ROS 2 parameter file:

    local_planner_node:
      ros__parameters:
        max_v: 0.5

The GUI also keeps its checklist progress in the same file, under a node name that no real node has:

    igvc_tuner:
      ros__parameters:
        steps_done: ['1', '2']

ros2 ignores a section whose node does not exist, so the file still works with `--params-file`.
"""
import difflib
import math
import os
import time

import yaml

META_NODE = 'igvc_tuner'
BLOCK_BEGIN = '# --- igvc_tuner export begin (written by tools/tuning/igvc_tuner_gui.py; edit with the GUI) ---'
BLOCK_END = '# --- igvc_tuner export end ---'

HERE = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.abspath(os.path.join(HERE, '..', '..'))
PROFILE_DIR = os.path.join(HERE, 'profiles')
CONFIG_FILE = os.path.join(REPO_ROOT, 'src', 'igvc_bringup', 'config', 'rover_params.yaml')
DEFAULT_PROFILE = os.path.join(PROFILE_DIR, 'current.yaml')


def norm_node(name):
    """'/ns/local_planner_node' -> 'local_planner_node'; '/**' -> '**'."""
    return str(name).strip('/').split('/')[-1]


def values_equal(a, b, rel=1e-9, abs_=1e-9):
    """Equality for parameter values: numbers by tolerance (int 1 == float 1.0), everything else exactly."""
    if isinstance(a, bool) or isinstance(b, bool):
        return isinstance(a, bool) and isinstance(b, bool) and a == b
    if isinstance(a, (int, float)) and isinstance(b, (int, float)):
        return math.isclose(float(a), float(b), rel_tol=rel, abs_tol=abs_)
    if isinstance(a, (list, tuple)) and isinstance(b, (list, tuple)):
        return len(a) == len(b) and all(values_equal(x, y) for x, y in zip(a, b))
    return a == b


def _clean(v):
    if hasattr(v, 'item'):          # numpy scalar
        v = v.item()
    if isinstance(v, tuple):
        v = list(v)
    return v


def read_yaml_params(path):
    """Read a ROS 2 parameter file. Returns {node: {name: value}} (node names without namespace). Raises ValueError on a bad file."""
    with open(path, 'r', encoding='utf-8') as f:
        doc = yaml.safe_load(f)
    return parse_params_doc(doc, path)


def parse_params_doc(doc, where='<yaml>'):
    if doc is None:
        return {}
    if not isinstance(doc, dict):
        raise ValueError('%s: top level must be a mapping of node names' % where)
    out = {}
    for node, body in doc.items():
        if not isinstance(body, dict) or 'ros__parameters' not in body:
            raise ValueError("%s: node '%s' has no ros__parameters section" % (where, node))
        params = body['ros__parameters'] or {}
        if not isinstance(params, dict):
            raise ValueError("%s: ros__parameters of '%s' is not a mapping" % (where, node))
        flat = {}
        _flatten('', params, flat)
        out.setdefault(norm_node(node), {}).update(flat)
    return out


def _flatten(prefix, d, out):
    # ROS 2 allows nested mappings: a.b.c is the parameter name 'a.b.c'
    for k, v in d.items():
        name = prefix + str(k)
        if isinstance(v, dict):
            _flatten(name + '.', v, out)
        else:
            out[name] = _clean(v)


def split_meta(params):
    """Return (params without the GUI section, meta dict)."""
    p = {n: dict(v) for n, v in params.items() if n != META_NODE}
    return p, dict(params.get(META_NODE, {}))


def load_profile(path):
    """Return (params, meta)."""
    return split_meta(read_yaml_params(path))


def dump_params(params, meta=None):
    doc = {}
    for node in sorted(params):
        if params[node]:
            doc[node] = {'ros__parameters': {k: _clean(v) for k, v in sorted(params[node].items())}}
    if meta:
        doc[META_NODE] = {'ros__parameters': {k: _clean(v) for k, v in meta.items()}}
    return yaml.safe_dump(doc, sort_keys=False, default_flow_style=None, width=120)


def save_profile(path, params, meta=None):
    """Write a profile atomically. params: {node: {name: value}}. meta: GUI data (progress). Returns the path."""
    path = os.path.abspath(path)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    header = '# IGVC tuner profile (ROS 2 parameter file). Load it with the GUI or: ros2 run <pkg> <node> --ros-args --params-file <this file>\n'
    text = header + dump_params(params, meta)
    tmp = path + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        f.write(text)
    os.replace(tmp, path)
    return path


def update_meta(path, **meta):
    """Merge GUI data into a profile file (creates the file when missing). Keeps all parameter values."""
    params, old = ({}, {})
    if os.path.exists(path):
        params, old = load_profile(path)
    old.update(meta)
    return save_profile(path, params, old)


def diff_params(a, b, nodes=None):
    """Compare two {node: {name: value}} dicts.
    Returns a list of (node, name, a_value, b_value) with the marker MISSING where one side has no value."""
    rows = []
    for node in sorted(set(a) | set(b)):
        if node == META_NODE or (nodes is not None and node not in nodes):
            continue
        da, db = a.get(node, {}), b.get(node, {})
        for name in sorted(set(da) | set(db)):
            va, vb = da.get(name, MISSING), db.get(name, MISSING)
            if va is MISSING or vb is MISSING or not values_equal(va, vb):
                rows.append((node, name, va, vb))
    return rows


class _Missing:
    def __repr__(self):
        return '<missing>'

    def __bool__(self):
        return False


MISSING = _Missing()


def format_diff(rows, a_label='profile', b_label='live'):
    if not rows:
        return 'No differences.'
    lines = ['%-28s %-28s %-22s %-22s' % ('node', 'parameter', a_label, b_label)]
    for node, name, va, vb in rows:
        lines.append('%-28s %-28s %-22s %-22s' % (node, name, _show(va), _show(vb)))
    return '\n'.join(lines)


def _show(v):
    return '-' if v is MISSING else repr(v)


# ---------------------------------------------------------------- the YAML config file (baseline for the "differs" marker)
def config_baseline(path=CONFIG_FILE, nodes=None):
    """Values the launch files give the nodes from rover_params.yaml: {node: {name: value}}.
    The '/**' section applies to every node; a section named like the node overrides it."""
    try:
        raw = read_yaml_params(path)
    except (OSError, ValueError, yaml.YAMLError):
        return {}
    wild = raw.get('**', {})
    names = set(nodes) if nodes is not None else set(raw) - {'**'}
    return {n: {**wild, **raw.get(n, {})} for n in names}


def split_managed_block(text):
    """Return (before, block_body or None, after). The managed block is the part that the GUI exports."""
    if BLOCK_BEGIN not in text:
        return text, None, ''
    before, rest = text.split(BLOCK_BEGIN, 1)
    if BLOCK_END not in rest:
        raise ValueError('export block start without an end marker')
    body, after = rest.split(BLOCK_END, 1)
    return before, body.strip('\n'), after.lstrip('\n')


def export_to_config_text(old_text, new_values, base_params=None):
    """Return the new text of rover_params.yaml with `new_values` ({node: {name: value}}) in a managed block at the end.
    The old text outside the block is kept byte for byte. Raises ValueError when a node already has a hand-written section
    (two sections with one key would make the file invalid)."""
    before, body, after = split_managed_block(old_text)
    existing = {}
    if body:
        existing = parse_params_doc(yaml.safe_load(body), 'managed block')
    outside = parse_params_doc(yaml.safe_load(before + after), 'config') if (before + after).strip() else {}
    merged = {n: dict(v) for n, v in existing.items()}
    for node, vals in new_values.items():
        if node in outside and node != '**':
            raise ValueError("'%s' already has a hand-written section in the file: edit that section by hand" % node)
        merged.setdefault(node, {}).update(vals)
    block = dump_params(merged).rstrip('\n')
    new = before.rstrip('\n') + '\n\n' + BLOCK_BEGIN + '\n' + block + '\n' + BLOCK_END + '\n'
    if after.strip():
        new += '\n' + after
    return new


def unified_diff(old_text, new_text, name='rover_params.yaml'):
    return ''.join(difflib.unified_diff(old_text.splitlines(True), new_text.splitlines(True),
                                        'a/' + name, 'b/' + name))


def backup_file(path, backup_dir=None):
    """Copy a file to <profiles>/backups/<name>.<timestamp>. Returns the backup path."""
    backup_dir = backup_dir or os.path.join(PROFILE_DIR, 'backups')
    os.makedirs(backup_dir, exist_ok=True)
    dst = os.path.join(backup_dir, '%s.%s' % (os.path.basename(path), time.strftime('%Y%m%d-%H%M%S')))
    with open(path, 'rb') as s, open(dst, 'wb') as d:
        d.write(s.read())
    return dst
