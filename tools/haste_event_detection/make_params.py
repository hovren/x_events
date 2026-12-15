#!/usr/bin/env python3
"""Merge an x_evaluate params yaml with one or more override yamls / KEY=VALUE pairs (later wins).

Usage: make_params.py BASE.yaml OUT.yaml [OVERRIDE.yaml | key=yaml_value ...]
"""
import sys
import yaml

base, out, *overrides = sys.argv[1:]
with open(base) as f:
    params = yaml.safe_load(f)
for o in overrides:
    if o.endswith('.yaml'):
        with open(o) as f:
            params.update(yaml.safe_load(f) or {})
    else:
        k, v = o.split('=', 1)
        params[k] = yaml.safe_load(v)
with open(out, 'w') as f:
    yaml.safe_dump(params, f, default_flow_style=None, sort_keys=False)
