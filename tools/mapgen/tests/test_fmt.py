import struct

import pytest

from lmap.fmt import (
    decode_tile,
    encode_tile,
    encode_varint,
    encode_zz,
    read_maps,
    write_maps,
)


def test_varint_values():
    assert encode_varint(0) == b"\x00"
    assert encode_varint(127) == b"\x7f"
    assert encode_varint(128) == b"\x80\x01"
    assert encode_zz(-1) == b"\x01"
    assert encode_zz(1) == b"\x02"
    assert encode_zz(-64) == b"\x7f"


def test_tile_roundtrip():
    layers = {7: [[(0, 0), (10, -3), (2000, 2000)]], 1: [[(5, 5), (6, 6)]]}
    assert decode_tile(encode_tile(layers)) == layers


def test_tile_layer_order():
    layers = {7: [[(0, 0), (1, 1)]], 1: [[(5, 5), (6, 6)]]}
    enc = encode_tile(layers)
    assert enc[0] == 1


def test_tile_drops_empty_and_short():
    layers = {3: [], 5: [[(1, 1)]], 7: [[(0, 0), (1, 1)]]}
    assert decode_tile(encode_tile(layers)) == {7: [[(0, 0), (1, 1)]]}


def test_tile_truncated():
    layers = {1: [[(5, 5), (6, 6)]], 7: [[(0, 0), (10, -3), (2000, 2000)]]}
    enc = encode_tile(layers)
    dec = decode_tile(enc[:-3])
    total = sum(len(v) for v in dec.values())
    assert total <= 2
    # Every returned line decoded fully and matches the original
    for layer, lines in dec.items():
        for line in lines:
            assert line in layers[layer]


def test_maps_header_and_index():
    tiles = {(300, 2300): b"ab", (299, 2300): b"c"}
    buf = write_maps(tiles)
    assert buf[0:4] == b"LMAP"
    (version, zone, hemi, tile_size, reserved, count,
     index_off, data_off, data_size, _crc) = struct.unpack_from("<HBBHHIIIII", buf, 4)
    assert (version, zone, hemi, tile_size, reserved, count) == (1, 19, ord("N"), 2000, 0, 2)
    assert index_off == 32
    assert data_off == 32 + 12 * 2
    assert data_size == 3
    te, tn, _off, _size = struct.unpack_from("<hhII", buf, index_off)
    assert te == 299 and tn == 2300
    assert read_maps(buf) == tiles


def test_maps_bad_crc():
    buf = bytearray(write_maps({(300, 2300): b"ab"}))
    buf[32] ^= 0x01
    with pytest.raises(ValueError):
        read_maps(bytes(buf))
