#!/usr/bin/env python3
"""Validate component manifests against library/common/manifest.schema.json.
Usage: validate_manifest.py path/to/manifest.yaml [...]
Prints one line per error: <file>: <json path>: <message>. Exit code 1 on errors."""
import json, sys, pathlib
import yaml, jsonschema

schema = json.loads((pathlib.Path(__file__).resolve().parent.parent / "manifest.schema.json").read_text())
validator = jsonschema.Draft202012Validator(schema)
bad = 0
for f in sys.argv[1:]:
    data = yaml.safe_load(open(f, encoding="utf-8"))
    errs = sorted(validator.iter_errors(data), key=lambda e: list(e.path))
    for e in errs:
        path = "/".join(str(p) for p in e.path) or "(root)"
        print(f"{f}: {path}: {e.message}")
    bad += len(errs)
    if not errs:
        print(f"{f}: OK")
sys.exit(1 if bad else 0)
