#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ecm_sim.py - tiny in-memory ECM used to self-test ref_tester.py without hardware (no threads, no timing).
It implements ONLY what the CAN map protocol specification describes; it is written from the same document,
so it proves the tester follows the document, not that the document matches a real ECM (the real-capture
comparison is in selftest.py).
"""
import os, struct
from ref_tester import SeedKey, REQ_ID, RSP_ID

HERE = os.path.dirname(os.path.abspath(__file__))


def pad8(b):
    return bytes(b) + bytes(8 - len(b))


class SimEcm:
    def __init__(self, tables=None, version=614, seed=0x1234):
        self.sk = SeedKey(tables or os.path.join(HERE, "..", "keytables"))
        self.flash = bytearray(b"\xFF" * 0x10000)            # S12X page 7F
        self.flash11 = bytearray(b"\xFF" * 0x4000)           # old CAN: linear 0x0F8000..0x0FBFFF
        self.dids = {
            0xF1F6: b"ECM0007664670", 0xF1EF: b"1HD1MA009EE002014", 0xF1EA: b"41001274    ",
            0xF1ED: b"14W1031689  ", 0xF1F5: struct.pack(">H", version), 0xF1F2: b"ECM0007664670",
            0xF1F4: bytes([0x01, 0x42, 0x00, 0x11]), 0xF1E8: bytes(8), 0x0100: bytes(2)}
        self.seed = seed
        self.mode, self.unlocked, self.session = "rom", False, 1
        self.rx = None
        self.tx = []                                          # CFs waiting for the tester's Flow Control
        self.dl_size, self.dl = 0, b""
        self.blocks = 0
        self.s11 = {}
        self.log = []                                         # (direction, payload) of complete messages

    # ---- ISO-TP layer ----
    def on_frame(self, data):
        out = []
        t = data[0] >> 4
        if t == 3:
            if self.tx and data[0] == 0x30 and data[1] == 0x00:      # the programs need exactly 30 00
                out, self.tx = self.tx, []
            return out
        if t == 0:
            return self._handle(bytes(data[1:1 + (data[0] & 0xF)]))
        if t == 1:
            n = ((data[0] & 0xF) << 8) | data[1]
            self.rx = [n, bytearray(data[2:8]), 1]
            return [(RSP_ID, pad8(b"\x30\x00\x00"))]
        if t == 2 and self.rx:
            n, buf, sn = self.rx
            if data[0] != (0x20 | (sn & 0xF)):
                self.rx = None
                return []
            buf += data[1:]
            self.rx[2] += 1
            if len(buf) >= n:
                self.rx = None
                return self._handle(bytes(buf[:n]))
        return out

    def _msg(self, p):
        """Frames for one outgoing message; CFs are held back until the tester's FC."""
        if len(p) <= 7:
            return [(RSP_ID, pad8(bytes([len(p)]) + p))]
        out = [(RSP_ID, bytes([0x10 | (len(p) >> 8), len(p) & 0xFF]) + p[:6])]
        pos, sn, cfs = 6, 1, []
        while pos < len(p):
            cfs.append((RSP_ID, pad8(bytes([0x20 | (sn & 0xF)]) + p[pos:pos + 7])))
            pos += 7
            sn += 1
        self.tx = cfs
        return out

    def _nrc(self, sid, nrc):
        return self._msg(bytes([0x7F, sid, nrc]))

    # ---- services ----
    def _handle(self, p):
        self.log.append(p)
        if self.mode == "rom":
            return self._rom(p)
        if self.mode == "s12x":
            return self._s12x(p)
        if self.mode == "s12x_w":
            return self._s12x_w(p)
        return self._s11(p)

    def _rom(self, p):
        sid = p[0]
        if sid == 0x10:
            self.session = p[1]
            return self._msg(bytes([0x50, p[1], 0x00, 0x32, 0x01, 0xF4]))
        if sid == 0x27 and p[1] == 0x01:
            return self._msg(bytes([0x67, 0x01, self.seed >> 8, self.seed & 0xFF]))
        if sid == 0x27 and p[1] == 0x02:
            table = SeedKey.select_table(b"\x62\xF1\xEA" + self.dids[0xF1EA], b"\x62\xF1\xF4" + self.dids[0xF1F4])
            exp = self.sk.key(bytes([self.seed >> 8, self.seed & 0xFF]), table, self.dids[0xF1F4][1])
            if bytes(p[2:4]) != exp:
                return self._nrc(0x27, 0x35)
            self.unlocked = True
            return self._msg(bytes([0x67, 0x02]))
        if sid == 0x22:
            did = (p[1] << 8) | p[2]
            return self._msg(bytes([0x62, p[1], p[2]]) + self.dids[did]) if did in self.dids else self._nrc(0x22, 0x31)
        if sid == 0x2E and p[1:3] == b"\xF1\xE8":
            self.dids[0xF1E8] = bytes(p[3:11])
            return self._msg(bytes([0x6E, 0xF1, 0xE8]))
        if sid == 0x2E and p[1:4] == b"\x01\x01\x00":
            return self._msg(bytes([0x6E, 0x01, 0x01]))
        if sid == 0x2F and p[1:4] == b"\x05\x08\x80":
            return self._msg(bytes([0x6F, 0x05, 0x08, 0x80, 0x01, 0x01]))
        if sid == 0x34 and len(p) == 11 and p[1] == 0 and p[2] == 0x44:
            if not self.unlocked:
                return self._nrc(0x34, 0x33)
            self.dl_size = struct.unpack(">I", p[7:11])[0]
            return self._msg(bytes([0x74, 0x20, 0x01, 0x02]))
        if sid == 0x36 and p[1] == 0x01 and self.dl_size and len(p) == self.dl_size + 2:
            image = p[2:]
            out = self._msg(bytes([0x76, 0x01]))
            load = (image[6] << 8) | image[7]
            if load == 0x1030:                                   # S12X program starts: 4 start-up frames
                self.mode = "s12x"
                for f in (b"\x23\x22\x07\x22\x07\x22", b"\x23\x22\x07\x10\x00\x00", b"\x23\xFC\x00\xFC\x00\xFC", b"\x23\xFC\x00\x00\x00\x00"):
                    out += self._msg(f)
            elif load == 0x0030:                                 # old-CAN program starts silently
                self.mode = "s11a"
            return out
        return self._nrc(sid, 0x11)

    def _reset(self):
        self.mode, self.unlocked, self.session = "rom", False, 1

    def _s12x(self, p):
        sid = p[0]
        if sid == 0x35 and len(p) == 7:
            pp, hh = p[4], p[5]
            data = bytes(self.flash[hh << 8:(hh + 1) << 8]) if pp == 0x7F else b"\xFF" * 256
            m = bytes([0x75]) + p[1:6] + b"\x00" + data
            m += struct.pack(">H", sum(m) & 0xFFFF)
            out = self._msg(m)
            if pp == 0x7F and hh == 0xFF:
                self.tx += self._msg(b"\x7F\x00\x00")
                self._reset()
            return out
        if sid == 0x34 and len(p) == 7:
            hdr = self.flash[0x4000:0x400C]
            nn = p[2]
            blank = all(b == 0xFF for b in hdr[2:12])
            if hdr[2:4] != b"\x00\x02" and not blank:
                self._reset()
                return self._msg(bytes([0x7F, 0x74, 0xFF]))
            if nn not in (0x28, 0x40):
                self._reset()
                return self._msg(bytes([0x7F, 0x74, 0x00]))
            for i in range(nn * 256):
                self.flash[0x4000 + i] = 0xFF
            self.blocks, self.mode = nn, "s12x_w"
            return self._msg(bytes([0x74]) + p[1:])
        if sid == 0x37:
            self._reset()
            return self._msg(bytes([0x77, p[1], p[2], 0xFF, 0xFF]))
        return []

    def _s12x_w(self, p):
        if p[0] == 0x36 and len(p) == 258:
            ss = p[1]
            off = (0x3F + ss) << 8
            self.flash[off:off + 256] = p[2:]
            out = self._msg(bytes([0x76, ss, 0x00]))
            self.blocks -= 1
            if self.blocks == 0:
                out += self._msg(b"\x7F\x00\x00")
                self._reset()
            return out
        return []

    def _s11(self, p):
        if p[0] == 0x10:                                     # a real program ends by a watchdog reset (modelled: next 10 xx)
            self._reset()
            return self._rom(p)
        if self.mode == "s11a" and p[0] == 0x35 and len(p) == 7:
            tt, ll = p[1], (p[2] << 8) | p[3]
            addr = (p[4] << 16) | (p[5] << 8) | p[6]
            if tt not in (0x20, 0x30, 0x40) or not 0 < ll <= 0x400:
                return []
            data = (bytes((self.flash11 + bytearray(b'\xFF'*0x10000))[addr - 0x0F8000:addr - 0x0F8000 + ll]) if addr >= 0x0F8000 else b'\xFF'*ll) if tt == 0x20 else bytes(ll)
            m = bytes([0x75]) + p[1:7] + data
            return self._msg(m + struct.pack(">H", sum(m) & 0xFFFF))
        if self.mode == "s11a" and p[0] == 0x34 and len(p) == 11 and p[2] == 0x44:
            self.mode, self.s11 = "s11d", {"got": 0, "total": 0, "first": True}
            return self._msg(bytes([0x74, 0x20, 0x08, 0x02]))
        if self.mode == "s11d" and p[0] == 0x36:
            st, ss, data = self.s11, p[1], p[2:]
            if st["first"]:
                if data[2:4] != b"\x00\x02":
                    self._reset()
                    return self._msg(bytes([0x7F, 0x36, 0xF5]))
                if self.flash11[0x10:0x12] != b"\xFF\xFF" and bytes(self.flash11[0x10:0x12]) != bytes(data[0x10:0x12]):
                    self._reset()
                    return self._msg(bytes([0x7F, 0x36, 0xF0]))
                st["total"] = ((data[10] << 8 | data[11]) - (data[6] << 8 | data[7]) + 1) & 0xFFFF
                for i in range(st["total"]):
                    self.flash11[i] = 0xFF
                st["first"] = False
            n = min(len(data), st["total"] - st["got"])
            self.flash11[st["got"]:st["got"] + n] = data[:n]
            st["got"] += n
            last = st["got"] >= st["total"]
            out = self._msg(bytes([0x76, ss, 0x86 if last else 0x00]))
            if last:
                self._reset()
            return out
        return []


class LoopBus:
    """Connects a tester directly to a SimEcm and records every frame the tester sends."""

    def __init__(self, sim):
        self.sim, self.q, self.sent = sim, [], []

    def send(self, cid, data):
        data = bytes(data)
        assert cid == REQ_ID and len(data) == 8
        self.sent.append(data)
        self.q += self.sim.on_frame(data)

    def recv(self, timeout):
        return self.q.pop(0) if self.q else None

    def flush(self):
        self.q.clear()
