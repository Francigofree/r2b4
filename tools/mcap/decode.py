"""Strict JSON decoding; original bytes remain authoritative."""
import json

def decode(raw: bytes):
    def pairs(items):
        result = {}
        for key, value in items:
            if key in result:
                raise ValueError('duplicate JSON object key')
            result[key] = value
        return result

    def constant(value):
        raise ValueError('non-JSON numeric constant: ' + value)

    try:
        text = raw.decode('utf-8')
    except UnicodeDecodeError:
        return 'INVALID_UTF8', None
    try:
        payload = json.loads(text, object_pairs_hook=pairs, parse_constant=constant)
        # Reject non-finite values produced by numeric overflow as well.
        json.dumps(payload, allow_nan=False)
        return 'JSON', payload
    except (ValueError, RecursionError):
        return 'INVALID_JSON', None

