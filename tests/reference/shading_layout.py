#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later

"""Offline GL843-like 504+8 shading layout model, not a scanner driver.

SANE 1.4.0's GL843 path copies 504 data bytes and skips 8 bytes in each
512-byte block. Reference OpticBook 4800 captures exhibit the same *geometry*,
but the skipped reference words are not all zero. This module intentionally
models only the positions: their hardware interpretation is unknown.

No access to a USB device, private image, or capture is necessary here.
"""
from __future__ import annotations


RECORD_SIZE = 4
ORDINARY_PER_BLOCK = 126
EXCEPTIONAL_PER_BLOCK = 2
BLOCK_RECORDS = ORDINARY_PER_BLOCK + EXCEPTIONAL_PER_BLOCK


def expected_shading_records(ordinary_count: int) -> int:
    """Number of four-byte records after 504+8 placement.

    The final 8-byte skip is present if and only if the last group of
    126 ordinary records is *complete*, including an exact multiple.
    """
    if ordinary_count <= 0:
        raise ValueError('Expected a positive number of ordinary records')
    return ordinary_count + 2 * (ordinary_count // ORDINARY_PER_BLOCK)


def pack_ordinary_with_empty_slots(ordinary_records: bytes) -> bytes:
    """Place ordinary records into GL843-like blocks, with zeroed slots.

    This builds a comparison *model* only. Zeroed slots must not be sent to
    the actual GL845 scanner without independent hardware safety validation.
    """
    if not ordinary_records or len(ordinary_records) % RECORD_SIZE:
        raise ValueError('Malformed ordinary four-byte records')
    output = bytearray()
    for start in range(0, len(ordinary_records), ORDINARY_PER_BLOCK * RECORD_SIZE):
        chunk = ordinary_records[start:start + ORDINARY_PER_BLOCK * RECORD_SIZE]
        output.extend(chunk)
        if len(chunk) == ORDINARY_PER_BLOCK * RECORD_SIZE:
            output.extend(b'\x00' * (EXCEPTIONAL_PER_BLOCK * RECORD_SIZE))
    return bytes(output)


def unpack_layout(payload: bytes, ordinary_count: int) -> tuple[bytes, bytes]:
    """Extract ordinary and exceptional bytes separately; never log them.

    The distinction is positional, not based on apparent word contents.
    """
    if not payload or len(payload) != expected_shading_records(ordinary_count) * RECORD_SIZE:
        raise ValueError('Shading payload does not match 126+2 geometry')
    ordinary = bytearray()
    exceptions = bytearray()
    for pos in range(len(payload) // RECORD_SIZE):
        record = payload[pos * RECORD_SIZE:(pos + 1) * RECORD_SIZE]
        (exceptions if pos % BLOCK_RECORDS >= ORDINARY_PER_BLOCK else ordinary).extend(record)
    if len(ordinary) != ordinary_count * RECORD_SIZE:
        raise ValueError('Ordinary record count does not match requested width')
    return bytes(ordinary), bytes(exceptions)


def summarize_exceptional_slots(first: bytes, second: bytes,
                                ordinary_count: int) -> dict:
    """Return safe aggregates; no exceptional word, position or bytes leak."""
    regular_a, exceptional_a = unpack_layout(first, ordinary_count)
    regular_b, exceptional_b = unpack_layout(second, ordinary_count)
    if len(regular_a) != len(regular_b) or len(exceptional_a) != len(exceptional_b):
        raise ValueError('Inconsistent upload geometry')
    # Structural byte comparison against an independently constructed layout.
    if (pack_ordinary_with_empty_slots(regular_a) !=
            _zero_exceptional_slots(first, ordinary_count)):
        raise ValueError('First upload does not fit GL843-like placement')
    if (pack_ordinary_with_empty_slots(regular_b) !=
            _zero_exceptional_slots(second, ordinary_count)):
        raise ValueError('Second upload does not fit GL843-like placement')
    records_a = [exceptional_a[i:i + RECORD_SIZE]
                 for i in range(0, len(exceptional_a), RECORD_SIZE)]
    records_b = [exceptional_b[i:i + RECORD_SIZE]
                 for i in range(0, len(exceptional_b), RECORD_SIZE)]
    return {
        'layout': 'GL843_like_504_data_bytes_plus_8_unclassified_bytes_per_complete_block',
        'ordinary_records': ordinary_count,
        'unclassified_records': len(records_a),
        'unclassified_first_words_changed_between_uploads': sum(
            a[:2] != b[:2] for a, b in zip(records_a, records_b)),
        'first_upload_unclassified_nonzero_second_words': sum(
            a[2:] != b'\x00\x00' for a in records_a),
        'second_upload_unclassified_nonzero_second_words': sum(
            b[2:] != b'\x00\x00' for b in records_b),
        'hardware_treatment_of_unclassified_slots_proven': False,
        'private_words_or_positions_exported': False,
    }


def _zero_exceptional_slots(payload: bytes, ordinary_count: int) -> bytes:
    """Canonicalize unknown bytes for structural comparison only."""
    ordinary, _unused = unpack_layout(payload, ordinary_count)
    output = bytearray(payload)
    for pos in range(len(output) // RECORD_SIZE):
        if pos % BLOCK_RECORDS >= ORDINARY_PER_BLOCK:
            output[pos * RECORD_SIZE:(pos + 1) * RECORD_SIZE] = b'\x00' * RECORD_SIZE
    return bytes(output)
