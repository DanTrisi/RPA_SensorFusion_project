"""Read a MADS bag (format v1, MADS v3 `mads record`) directly in Python, no MADS needed.

Format: mads-src/MADS/src/bag.hpp. Each record is [timestamp ns][topic][parts]. A JSON
message is either one part (header-less, raw snappy if it was compressed on the wire, plain
text otherwise) or two parts ([12-byte "MADS" frame header][JSON text]).

    from mads_bag import read_bag
    for t_ns, topic, payload in read_bag("bags/x.bag", topics={"driver", "htc"}):
        ...   # payload is the decoded JSON dict, t_ns the recording time [ns]
"""
import json
import struct


def snappy_decompress(buf):
    """Raw snappy block decompression (no framing), pure Python."""
    # preamble: uncompressed length as a varint
    n = shift = pos = 0
    while True:
        b = buf[pos]
        pos += 1
        n |= (b & 0x7F) << shift
        shift += 7
        if b < 0x80:
            break
    out = bytearray()
    while pos < len(buf):
        tag = buf[pos]
        pos += 1
        kind = tag & 3
        if kind == 0:  # literal
            ln = tag >> 2
            if ln >= 60:
                nb = ln - 59
                ln = int.from_bytes(buf[pos:pos + nb], "little")
                pos += nb
            ln += 1
            out += buf[pos:pos + ln]
            pos += ln
            continue
        if kind == 1:  # copy, 1-byte offset
            ln = ((tag >> 2) & 7) + 4
            off = ((tag >> 5) << 8) | buf[pos]
            pos += 1
        elif kind == 2:  # copy, 2-byte offset
            ln = (tag >> 2) + 1
            off = int.from_bytes(buf[pos:pos + 2], "little")
            pos += 2
        else:  # copy, 4-byte offset
            ln = (tag >> 2) + 1
            off = int.from_bytes(buf[pos:pos + 4], "little")
            pos += 4
        start = len(out) - off
        if off >= ln:
            out += out[start:start + ln]
        else:  # overlapping copy
            for i in range(ln):
                out.append(out[start + i])
    if len(out) != n:
        raise ValueError(f"snappy: expected {n} bytes, got {len(out)}")
    return bytes(out)


def _decode(parts):
    body = parts[-1]
    if len(parts) == 1 and body[:1] != b"{":
        body = snappy_decompress(body)
    return json.loads(body)


def read_bag(path, topics=None):
    """Yield (t_ns, topic, payload dict) for every JSON record (of `topics`, if given)."""
    with open(path, "rb") as f:
        b = f.read()
    if b[:4] != b"MBAG":
        raise ValueError(f"{path}: not a MADS bag")
    _, flags = struct.unpack_from("<II", b, 4)
    o = 12
    while o + 4 <= len(b) and b[o:o + 4] != b"MBFT":
        ln, = struct.unpack_from("<I", b, o)
        s, e = o + 4, o + 4 + ln
        if e > len(b):
            break  # truncated last record (recorder killed)
        t_ns, tl = struct.unpack_from("<qI", b, s)
        p = s + 12
        topic = b[p:p + tl].decode()
        p += tl
        o = e
        if topics is not None and topic not in topics:
            continue
        n, = struct.unpack_from("<I", b, p)
        p += 4
        parts = []
        for _ in range(n):
            pl, = struct.unpack_from("<I", b, p)
            parts.append(b[p + 4:p + 4 + pl])
            p += 4 + pl
        try:
            yield t_ns, topic, _decode(parts)
        except (ValueError, UnicodeDecodeError):
            continue  # binary blob or unreadable frame
