"""Tests for tools/sismo_smp.py and the dfu upload of tools/sismo_dl.py
(step 10b, no node needed).

Run: uv run --with pytest --with numpy --with pyserial pytest tools -q
"""

import hashlib
import struct

import pytest
import sismo_dl as s
import sismo_smp as smp


def make_image(body: bytes, version=(0, 1, 2, 3), prot: bool = True) -> bytes:
    """A signed MCUboot image as imgtool lays it out: 0x200-byte header,
    body, optional protected TLVs, then the TLVs with the SHA-256."""
    hdr_size = 0x200
    prot_tlv = b""
    if prot:
        entry = struct.pack("<HH", 0x50, 4) + b"\x01\x00\x00\x00"
        prot_tlv = struct.pack("<HH", smp.TLV_PROT_INFO_MAGIC,
                               4 + len(entry)) + entry
    hdr = struct.pack("<IIHHII", smp.IMAGE_MAGIC, 0, hdr_size, len(prot_tlv),
                      len(body), 0)
    hdr += struct.pack("<BBHI", *version) + bytes(4)
    hdr = hdr.ljust(hdr_size, b"\x00")
    digest = hashlib.sha256(hdr + body + prot_tlv).digest()
    tlvs = struct.pack("<HH", smp.TLV_SHA256, 32) + digest
    tlvs += struct.pack("<HH", 0x22, 8) + bytes(8)  # a signature stand-in
    info = struct.pack("<HH", smp.TLV_INFO_MAGIC, 4 + len(tlvs))
    return hdr + body + prot_tlv + info + tlvs


# ---- CBOR ------------------------------------------------------------------

@pytest.mark.parametrize("obj, enc", [
    (0, "00"), (23, "17"), (24, "1818"), (1000, "1903e8"),
    (1000000, "1a000f4240"), (-1, "20"), (-1000, "3903e7"),
    (b"\x01\x02", "420102"), ("a", "6161"), ([1, 2], "820102"),
    ({"a": 1}, "a1616101"), (True, "f5"), (False, "f4"),
])
def test_cbor_rfc8949_vectors(obj, enc):
    assert smp.cbor_dumps(obj).hex() == enc
    assert smp.cbor_loads(bytes.fromhex(enc)) == obj


def test_cbor_roundtrip_and_indefinite():
    obj = {"images": [{"image": 0, "slot": 1, "hash": bytes(range(32)),
                       "version": "0.1.1", "pending": True}], "off": 70000}
    assert smp.cbor_loads(smp.cbor_dumps(obj)) == obj
    # Indefinite map and array, as zcbor may write them.
    assert smp.cbor_loads(bytes.fromhex("bf6161 9f0102ff ff")) == {"a": [1, 2]}
    with pytest.raises(ValueError):
        smp.cbor_loads(bytes.fromhex("1903"))          # truncated
    with pytest.raises(ValueError):
        smp.cbor_loads(bytes.fromhex("0000"))          # trailing


# ---- SMP header --------------------------------------------------------------

def test_smp_packet_header():
    pkt = smp.smp_packet(smp.OP_WRITE, smp.GROUP_IMAGE, smp.IMG_UPLOAD, 0x1FF,
                         {"off": 0})
    op, flags, ln, grp, seq, cmd = struct.unpack_from(smp.SMP_HDR, pkt)
    assert op == 0x0A            # version 1 (SMP v2), write
    assert (flags, grp, seq, cmd) == (0, 1, 0xFF, 1)
    assert ln == len(pkt) - 8


def reply(op, grp, cmd, seq, body):
    payload = smp.cbor_dumps(body)
    return struct.pack(smp.SMP_HDR, 0x08 | (op + 1), 0, len(payload), grp,
                       seq, cmd) + payload


def test_smp_parse_checks_and_errors():
    ok = reply(smp.OP_READ, 1, 0, 5, {"images": []})
    assert smp.smp_parse(ok, smp.OP_READ, 1, 0, 5) == {"images": []}
    with pytest.raises(smp.SmpError, match="does not match"):
        smp.smp_parse(ok, smp.OP_READ, 1, 0, 6)
    with pytest.raises(smp.SmpError, match="length"):
        smp.smp_parse(ok + b"\x00", smp.OP_READ, 1, 0, 5)
    with pytest.raises(smp.SmpError, match="rc 3"):
        smp.smp_parse(reply(smp.OP_READ, 1, 0, 5, {"rc": 3}),
                      smp.OP_READ, 1, 0, 5)
    with pytest.raises(smp.SmpError, match="no free slot"):
        smp.smp_parse(reply(smp.OP_WRITE, 1, 1, 5,
                            {"err": {"group": 1, "rc": 9}}),
                      smp.OP_WRITE, 1, 1, 5)


def test_chunk_size_fits_the_packet():
    for total in (1000, 425895, 10_000_000):
        size = smp.chunk_size(2048, 0, total)
        first = smp.smp_packet(smp.OP_WRITE, 1, 1, 255, smp.upload_body(
            0, 0, bytes(size), total, bytes(32)))
        later = smp.smp_packet(smp.OP_WRITE, 1, 1, 255, smp.upload_body(
            0, total - 1, bytes(size), total, bytes(32)))
        assert len(first) <= 2048 and len(later) <= 2048
        assert size > 1900
        more = smp.chunk_size(2048, 0, total, first=False)
        later = smp.smp_packet(smp.OP_WRITE, 1, 1, 255, smp.upload_body(
            0, total - 1, bytes(more), total, bytes(32)))
        assert len(later) <= 2048 and more > size
    with pytest.raises(ValueError):
        smp.chunk_size(60, 0, 1000)


# ---- MCUboot images ----------------------------------------------------------

def test_image_info_version_and_hash():
    body = bytes(range(256)) * 10
    data = make_image(body)
    version, h = smp.image_info(data)
    assert version == "0.1.2+3"
    hdr_prot = data[:0x200 + len(body)]
    assert len(h) == 32 and h != hashlib.sha256(hdr_prot).digest()
    assert smp.image_info(make_image(body, prot=False))[0] == "0.1.2+3"
    with pytest.raises(ValueError, match="magic"):
        smp.image_info(bytes(64))


def test_load_images_from_zip(tmp_path):
    app, net = make_image(b"A" * 3000), make_image(b"N" * 1000, (1, 0, 0, 0))
    man = {"files": [
        {"image_index": "0", "file": "SISMO_node.signed.bin",
         "board": "nrf5340dk"},
        {"image_index": "1", "file": "ipc_radio.bin",
         "board": "nrf5340dk/nrf5340/cpunet"}]}
    z = tmp_path / "dfu_application.zip"
    z.write_bytes(smp.zip_bytes(man, {"SISMO_node.signed.bin": app,
                                      "ipc_radio.bin": net}))
    imgs = smp.load_images(str(z))
    assert [(i.image, i.version, i.board) for i in imgs] == [
        (0, "0.1.2+3", "nrf5340dk"), (1, "1.0.0+0", "nrf5340dk/nrf5340/cpunet")]
    assert imgs[0].sha256 == hashlib.sha256(app).digest()
    b = tmp_path / "app.bin"
    b.write_bytes(app)
    assert smp.load_images(str(b))[0].image == 0


# ---- Upload through DFU_SMP (sismo_dl) -------------------------------------

class FakeNode(s.Link):
    """Answers DFU_SMP like MCUmgr's image group, writing into slot."""

    def __init__(self, drop_reply_at=None):
        super().__init__(timeout=1.0, retries=3)
        self.slot = bytearray()
        self.total = None
        self.max_req = 0
        self.drop_reply_at = drop_reply_at
        self.out = []

    def _write(self, frame):
        f = s.Frame(frame[2], frame[3], 0, frame[4:-2])
        self.max_req = max(self.max_req, len(f.payload))
        op, _fl, _ln, grp, seq, cmd = struct.unpack_from(smp.SMP_HDR,
                                                         f.payload)
        body = smp.cbor_loads(f.payload[8:])
        assert (op & 7, grp, cmd) == (smp.OP_WRITE, 1, 1)
        if body["off"] == 0:
            self.total = body["len"]
            assert body["sha"] and body["image"] == 0
            self.slot = bytearray()
        if body["off"] == len(self.slot):   # MCUmgr ignores a repeat
            self.slot += body["data"]
        rsp = reply(smp.OP_WRITE, 1, 1, seq, {"rc": 0, "off": len(self.slot)})
        if self.drop_reply_at is not None and body["off"] == self.drop_reply_at:
            self.drop_reply_at = None      # this reply is lost once
            return
        self.out.append(s.Frame(f.id, f.seq, 0, rsp))

    def frames(self, timeout):
        while self.out:
            yield self.out.pop(0)


@pytest.mark.parametrize("drop", [None, 0, 4048])
def test_upload_whole_image_even_with_a_lost_reply(drop):
    data = make_image(bytes((i * 7) & 0xFF for i in range(9000)))
    img = smp.Image(0, "app", data, *smp.image_info(data))
    node = FakeNode(drop_reply_at=drop)
    seen = []
    s.Smp(node).upload(img, s.DFU_SMP_MAX_USB,
                       lambda off, total: seen.append(off))
    assert bytes(node.slot) == data
    assert node.total == len(data)
    assert node.max_req <= s.DFU_SMP_MAX_USB
    assert seen[-1] == len(data)


def test_slot_helpers():
    imgs = [{"image": 0, "slot": 0, "hash": b"a", "active": True},
            {"image": 0, "slot": 1, "hash": b"b", "pending": True}]
    assert s.slot_hash(imgs, 0, 1) == b"b"
    assert s.slot_hash(imgs, 1, 1) is None
    assert "pending" in s.describe_slots(imgs)


# ---- Packet size per link (step 10b-3) -------------------------------------

class FakeRx(s.Receiver):
    """A Receiver without a port: R_GET_VERSION gives max_env."""

    def __init__(self, max_env):
        s.Link.__init__(self, timeout=1.0, retries=1)
        self.max_env = max_env

    def receiver_request(self, name, payload=b"", ok_only=True):
        assert name == "R_GET_VERSION"
        p = struct.pack("<BBBB8s8sHB", 0, 1, 0, 4, b"", b"", self.max_env, 4)
        return s.Frame(0x80, 0, 0, p)


def test_dfu_max_packet_per_link():
    usb = object.__new__(s.Node)
    assert s.dfu_max_packet(usb) == 2048
    ble = object.__new__(s.BleNode)
    ble.max_frame = 495
    assert s.dfu_max_packet(ble) == 489
    ble.max_frame = 244          # a smaller ATT MTU (247)
    assert s.dfu_max_packet(ble) == 238
    ble.max_frame = 524          # a larger one: the node's 495 still holds
    assert s.dfu_max_packet(ble) == 489
    assert s.dfu_max_packet(FakeRx(496)) == 489
    assert s.dfu_max_packet(FakeRx(65)) == 58   # receiver before 10b-3
    with pytest.raises(ValueError):
        smp.chunk_size(58, 0, 425_000)


@pytest.mark.parametrize("drop", [None, 0, 1312])
def test_upload_in_ble_sized_requests(drop):
    data = make_image(bytes((i * 3) & 0xFF for i in range(5000)))
    img = smp.Image(0, "app", data, *smp.image_info(data))
    node = FakeNode(drop_reply_at=drop)
    assert smp.chunk_size(489, 0, len(data)) >= 400
    assert smp.chunk_size(489, 0, len(data), first=False) >= 440
    s.Smp(node).upload(img, 489)
    assert bytes(node.slot) == data
    assert node.max_req <= 489