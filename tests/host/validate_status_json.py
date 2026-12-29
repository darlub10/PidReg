#!/usr/bin/env python3
"""Validate a PidReg ``GET /status`` response against the firmware schema.

Stdlib-only. Usage (from the repository root)::

    python3 tests/host/validate_status_json.py tests/host/status_sample.json
    curl -s http://192.168.4.1/status | python3 tests/host/validate_status_json.py
    curl -s http://192.168.4.1/status | python3 tests/host/validate_status_json.py -
    python3 tests/host/validate_status_json.py - < saved_status.json

With no argument (or ``-``) the JSON is read from stdin.

Checks are schema-level only (field presence, JSON types and ranges from
``docs/API_SCHEMA.md`` section 1 / ``generate_status_json()`` in
``main/presentation/api_handlers.c``). Whether ``measured``/``target`` are ``null`` depends
on sensor validity and regulation state, so that invariant is deliberately
not enforced. Exits 0 when valid; exits non-zero with one message per
problem (to stderr) otherwise.
"""

import argparse
import json
import math
import sys


def _is_int(value):
    # bool is a subclass of int in Python but a distinct JSON type.
    return isinstance(value, int) and not isinstance(value, bool)


def _is_number(value):
    return (
        isinstance(value, (int, float))
        and not isinstance(value, bool)
        and math.isfinite(value)
    )


def _check_number_or_null(errors, field, value):
    if value is not None and not _is_number(value):
        errors.append(f"'{field}' must be a finite number or null, got {value!r}")


def _check_int(errors, field, value, minimum=None, maximum=None):
    if not _is_int(value):
        errors.append(f"'{field}' must be an integer, got {value!r}")
        return
    if minimum is not None and value < minimum:
        errors.append(f"'{field}' must be >= {minimum}, got {value}")
    if maximum is not None and value > maximum:
        errors.append(f"'{field}' must be <= {maximum}, got {value}")


def _check_zero_or_one(errors, field, value):
    if not _is_int(value) or value not in (0, 1):
        errors.append(f"'{field}' must be the integer 0 or 1, got {value!r}")


def validate(document):
    """Return a list of validation error strings (empty when valid)."""
    if not isinstance(document, dict):
        return [f"top-level value must be a JSON object, got {type(document).__name__}"]

    errors = []

    required = [
        "measured",
        "target",
        "elapsed",
        "remaining",
        "total",
        "pwm_duty",
        "regulating",
        "session_id",
        "mode",
        "point_temp",
        "point_time",
        "curve_temp",
        "curve_time",
        "sensor_error",
        "system_error",
        "error_code",
    ]
    for field in required:
        if field not in document:
            errors.append(f"missing required field '{field}'")

    if "measured" in document:
        _check_number_or_null(errors, "measured", document["measured"])
    if "target" in document:
        _check_number_or_null(errors, "target", document["target"])
    for field in ("elapsed", "remaining", "total", "session_id", "point_time", "curve_time"):
        if field in document:
            _check_int(errors, field, document[field], minimum=0)
    if "pwm_duty" in document:
        _check_int(errors, "pwm_duty", document["pwm_duty"], minimum=0, maximum=100)
    if "regulating" in document:
        _check_zero_or_one(errors, "regulating", document["regulating"])
    if "mode" in document:
        _check_zero_or_one(errors, "mode", document["mode"])
    for field in ("point_temp", "curve_temp"):
        if field in document:
            _check_int(errors, field, document[field])
    if "sensor_error" in document and not isinstance(document["sensor_error"], bool):
        errors.append(f"'sensor_error' must be a boolean, got {document['sensor_error']!r}")
    if "system_error" in document:
        value = document["system_error"]
        if value is not None and not isinstance(value, str):
            errors.append(f"'system_error' must be a string or null, got {value!r}")
    if "error_code" in document:
        _check_int(errors, "error_code", document["error_code"])

    return errors


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Validate a PidReg /status JSON document (file argument or stdin)."
    )
    parser.add_argument(
        "path",
        nargs="?",
        help="path to a /status JSON file; omit or pass '-' to read stdin",
    )
    args = parser.parse_args(argv)

    try:
        if args.path and args.path != "-":
            with open(args.path, "r", encoding="utf-8") as handle:
                text = handle.read()
            source = args.path
        else:
            text = sys.stdin.read()
            source = "<stdin>"
    except OSError as exc:
        print(f"ERROR: cannot read input: {exc}", file=sys.stderr)
        return 1

    try:
        document = json.loads(text)
    except json.JSONDecodeError as exc:
        print(f"ERROR: invalid JSON in {source}: {exc}", file=sys.stderr)
        return 1

    errors = validate(document)
    if errors:
        for error in errors:
            print(f"ERROR: {error}", file=sys.stderr)
        print(f"INVALID: {source} failed /status validation ({len(errors)} error(s))", file=sys.stderr)
        return 1

    print(f"OK: {source} is a valid /status response")
    return 0


if __name__ == "__main__":
    sys.exit(main())
