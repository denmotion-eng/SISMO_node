"""SMP (MCUmgr) client pieces for SISMO firmware updates (step 10b,
docs/dfu.md): a minimal CBOR codec, the SMP header, the image group's
upload, state and the MCUboot image hash. No dependencies, so the PC tool
and SISMO_web can share it.

The SMP packets travel inside the SISMO protocol's DFU_SMP request
(docs/protocol.md 5.6); this module only builds and parses them.

References: the Zephyr MCUmgr SMP protocol and image management group
(SMP version 1 header), MCUboot's image format (header and TLVs).
"""

from __future__ import annotations

import hashlib
import io
import json
import struct
import zipfile
from dataclasses import dataclass

# ---- CBOR (RFC 8949): what the image group uses ---------------------------


def _head(major: int, value: int) -> bytes:
    if value < 24:
        return bytes([(major << 5) | value])
    for add, fmt in ((24, ">B"), (25, ">H"), (26, ">I"), (27, ">Q")):
        if value < (1 << (8 * struct.calcsize(fmt))):
            return bytes([(major << 5) | add]) + struct.pack(fmt, value)
    raise ValueError("CBOR value too large")


def cbor_dumps(obj) -> bytes:
    """Encode bool, int, bytes, str, list and dict (definite lengths)."""
    if obj is True:
        return b"\xf5"
    if obj is False:
        return b"\xf4"
    if obj is None:
        return b"\xf6"
    if isinstance(obj, int):
        return _head(0, obj) if obj >= 0 else _head(1, -1 - obj)
    if isinstance(obj, (bytes, bytearray, memoryview)):
        b = bytes(obj)
        return _head(2, len(b)) + b
    if isinstance(obj, str):
        b = obj.encode()
        return _head(3, len(b)) + b
    if isinstance(obj, (list, tuple)):
        return _head(4, len(obj)) + b"".join(cbor_dumps(x) for x in obj)
    if isinstance(obj, dict):
        return _head(5, len(obj)) + b"".join(
            cbor_dumps(k) + cbor_dumps(v) for k, v in obj.items())
    raise TypeError(f"CBOR: cannot encode {type(obj).__name__}")


def _load(buf: bytes, pos: int):
    if pos >= len(buf):
        raise ValueError("CBOR: truncated")
    ib = buf[pos]
    pos += 1
    major, add = ib >> 5, ib & 0x1F
    if major == 7:
        simple = {20: False, 21: True, 22: None}
        if add in simple:
            return simple[add], pos
        if add == 31:
            return _BREAK, pos
        raise ValueError(f"CBOR: simple/float 0x{ib:02x} not supported")
    if add < 24:
        val = add
    elif add in (24, 25, 26, 27):
        n = 1 << (add - 24)
        if pos + n > len(buf):
            raise ValueError("CBOR: truncated")
        val = int.from_bytes(buf[pos:pos + n], "big")
        pos += n
    elif add == 31 and major in (2, 3, 4, 5):
        val = -1  # indefinite length
    else:
        raise ValueError(f"CBOR: bad additional info {add}")
    if major == 0:
        return val, pos
    if major == 1:
        return -1 - val, pos
    if major in (2, 3):
        if val < 0:
            parts = []
            while True:
                part, pos = _load(buf, pos)
                if part is _BREAK:
                    break
                parts.append(part)
            data = b"".join(p if isinstance(p, bytes) else p.encode()
                            for p in parts)
        else:
            if pos + val > len(buf):
                raise ValueError("CBOR: truncated")
            data = bytes(buf[pos:pos + val])
            pos += val
        return (data if major == 2 else data.decode()), pos
    if major == 4:
        out = []
        while val < 0 or len(out) < val:
            item, pos = _load(buf, pos)
            if item is _BREAK:
                break
            out.append(item)
        return out, pos
    if major == 5:
        d = {}
        while val < 0 or len(d) < val:
            k, pos = _load(buf, pos)
            if k is _BREAK:
                break
            d[k], pos = _load(buf, pos)
        return d, pos
    # major 6: a tag, keep the tagged item
    return _load(buf, pos)


class _Break:
    pass


_BREAK = _Break()


def cbor_loads(buf: bytes):
    obj, pos = _load(bytes(buf), 0)
    if pos != len(buf):
        raise ValueError("CBOR: trailing bytes")
    return obj


# ---- SMP header ------------------------------------------------------------

SMP_HDR = ">BBHHBB"           # op, flags, len, group, seq, command
SMP_HDR_LEN = 8
OP_READ, OP_READ_RSP, OP_WRITE, OP_WRITE_RSP = 0, 1, 2, 3
SMP_VERSION = 1               # SMP version 2 header ("err" responses)
GROUP_IMAGE = 1
IMG_STATE, IMG_UPLOAD = 0, 1


class SmpError(Exception):
    pass


def smp_packet(op: int, group: int, cmd: int, seq: int, body: dict) -> bytes:
    payload = cbor_dumps(body)
    return struct.pack(SMP_HDR, (SMP_VERSION << 3) | op, 0, len(payload),
                       group, seq & 0xFF, cmd) + payload


def smp_parse(pkt: bytes, op: int, group: int, cmd: int, seq: int) -> dict:
    """Check a reply's header against its request and return its body; an
    error (SMP v1 "rc" or v2 "err") raises SmpError."""
    if len(pkt) < SMP_HDR_LEN:
        raise SmpError("SMP reply too short")
    hop, _flags, ln, grp, sq, cm = struct.unpack_from(SMP_HDR, pkt)
    if ((hop & 0x07) != op + 1 or grp != group or cm != cmd or
            sq != (seq & 0xFF)):
        raise SmpError("SMP reply does not match its request")
    if len(pkt) != SMP_HDR_LEN + ln:
        raise SmpError("SMP reply length mismatch")
    body = cbor_loads(pkt[SMP_HDR_LEN:]) if ln else {}
    if not isinstance(body, dict):
        raise SmpError("SMP reply is not a map")
    if body.get("rc", 0) != 0:
        raise SmpError(f"SMP error rc {body['rc']} ({MGMT_ERR.get(body['rc'], '?')})")
    err = body.get("err")
    if isinstance(err, dict) and err.get("rc", 0) != 0:
        raise SmpError(f"SMP error group {err.get('group')} rc {err['rc']}"
                       + (f" ({IMG_ERR[err['rc']]})"
                          if err.get("group") == GROUP_IMAGE and
                          err["rc"] in IMG_ERR else ""))
    return body


MGMT_ERR = {1: "unknown", 2: "no memory", 3: "invalid value", 4: "timeout",
            5: "no entry", 6: "bad state", 7: "message too large",
            8: "not supported", 9: "corrupt", 10: "busy",
            11: "access denied"}
IMG_ERR = {2: "flash config query failed", 3: "no image", 4: "no TLVs",
           5: "invalid TLV", 6: "TLV multiple hashes found",
           7: "TLV invalid size", 8: "hash not found", 9: "no free slot",
           10: "flash open failed", 11: "flash read failed",
           12: "flash write failed", 13: "flash erase failed",
           14: "invalid slot", 15: "no free memory", 16: "flash context "
           "already set", 17: "flash context not set", 18: "flash area "
           "device null", 19: "invalid page offset", 20: "invalid offset",
           21: "invalid length", 22: "invalid image header", 23: "invalid "
           "image header magic", 24: "invalid hash", 25: "invalid flash "
           "address", 26: "version get failed", 27: "current version is "
           "newer", 28: "image already pending", 29: "invalid image vector "
           "table", 30: "invalid image too large", 31: "invalid image data "
           "overrun", 32: "image confirmation denied", 33: "image setting "
           "test to active denied", 34: "active slot not known"}


def upload_body(image: int, off: int, data: bytes, total: int,
                sha: bytes) -> dict:
    """Image upload request: the first chunk carries the length and hash."""
    body = {"image": image, "off": off, "data": data}
    if off == 0:
        body["len"] = total
        body["sha"] = sha
    return body


def chunk_size(max_packet: int, image: int, total: int,
               first: bool = True) -> int:
    """Largest data chunk whose upload request fits max_packet: the first
    chunk (with len and sha) or a later one (about 45 bytes more data)."""
    off = 0 if first else max(total - 1, 1)
    empty = smp_packet(OP_WRITE, GROUP_IMAGE, IMG_UPLOAD, 0,
                       upload_body(image, off, b"", total, bytes(32)))
    # +4: the data's CBOR length head grows from 1 to up to 3 bytes, and a
    # later "off" up to 5; keep the margin even.
    room = max_packet - len(empty) - 4
    if room < 16:
        raise ValueError("SMP packet too small for an upload")
    return room & ~3


# ---- MCUboot images --------------------------------------------------------

IMAGE_MAGIC = 0x96F3B83D
TLV_INFO_MAGIC = 0x6907
TLV_PROT_INFO_MAGIC = 0x6908
TLV_SHA256 = 0x10


@dataclass
class Image:
    image: int          # MCUmgr image number: 0 app core, 1 network core
    name: str
    data: bytes
    version: str
    hash: bytes         # SHA-256 TLV: what MCUmgr's image state lists
    board: str = ""

    @property
    def sha256(self) -> bytes:
        """Of the whole file: the upload's "sha"."""
        return hashlib.sha256(self.data).digest()


def image_info(data: bytes) -> tuple[str, bytes]:
    """Version and SHA-256 TLV of a signed MCUboot image."""
    if len(data) < 32:
        raise ValueError("not an MCUboot image (too short)")
    magic, _load_addr, hdr_size, prot_size, img_size, _flags = struct.unpack_from(
        "<IIHHII", data)
    if magic != IMAGE_MAGIC:
        raise ValueError("not an MCUboot image (bad magic)")
    major, minor, rev, build = struct.unpack_from("<BBHI", data, 20)
    version = f"{major}.{minor}.{rev}+{build}"
    off = hdr_size + img_size
    if prot_size:
        m, _ = struct.unpack_from("<HH", data, off)
        if m != TLV_PROT_INFO_MAGIC:
            raise ValueError("bad protected TLV area")
        off += prot_size
    m, tlv_len = struct.unpack_from("<HH", data, off)
    if m != TLV_INFO_MAGIC:
        raise ValueError("bad TLV area")
    end = off + tlv_len
    off += 4
    while off + 4 <= end:
        t, ln = struct.unpack_from("<HH", data, off)
        if t == TLV_SHA256:
            return version, bytes(data[off + 4:off + 4 + ln])
        off += 4 + ln
    raise ValueError("no SHA-256 TLV")


def load_images(path: str) -> list[Image]:
    """The images of a sysbuild dfu_application.zip (in manifest order), or
    one signed .bin (image 0)."""
    if str(path).lower().endswith(".zip"):
        with zipfile.ZipFile(path) as z:
            man = json.loads(z.read("manifest.json"))
            out = []
            for f in man["files"]:
                data = z.read(f["file"])
                ver, h = image_info(data)
                out.append(Image(int(f["image_index"]), f["file"], data, ver,
                                 h, f.get("board", "")))
            return out
    with open(path, "rb") as fh:
        data = fh.read()
    ver, h = image_info(data)
    return [Image(0, str(path), data, ver, h)]


def zip_bytes(manifest: dict, files: dict[str, bytes]) -> bytes:
    """A dfu_application.zip in memory (tests)."""
    b = io.BytesIO()
    with zipfile.ZipFile(b, "w") as z:
        z.writestr("manifest.json", json.dumps(manifest))
        for name, data in files.items():
            z.writestr(name, data)
    return b.getvalue()
