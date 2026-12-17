"""PDO layout and fixed-point codec for the Axon 6.2 process data.

The firmware's fixed_point objects do: fixed = (float - shift) / step  (saturated int16)
and                                     float = fixed * step + shift
with shift and step published as services fixed_point__<group>__shift / __step.
"""
import struct
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

from .axon_defs import fxp_group_for, MUX_IDS

INT16_MIN, INT16_MAX = -32768, 32767


@dataclass
class Field:
    name: str
    bits: int
    kind: str          # 'f' float32, 'u' unsigned, 'i' signed
    offset: int = 0    # byte offset inside the PDO image
    fxp_group: Optional[str] = None


@dataclass
class FxpScale:
    shift: float = 0.0
    step: float = 0.0

    def decode(self, raw: int) -> float:
        return raw * self.step + self.shift

    def valid(self) -> bool:
        return self.step == self.step and self.shift == self.shift and self.step > 0.0   # finite, positive step

    def encode(self, value: float) -> int:
        if not self.valid() or value != value:
            return 0
        if self.step == 0.0:
            return 0
        raw = int(round((value - self.shift) / self.step))
        return max(INT16_MIN, min(INT16_MAX, raw))

    def limits(self) -> Tuple[float, float]:
        return self.decode(INT16_MIN), self.decode(INT16_MAX)


@dataclass
class PdoLayout:
    fields: List[Field] = field(default_factory=list)
    size: int = 0

    @classmethod
    def from_entries(cls, entries: List[Tuple[str, int, str]]) -> "PdoLayout":
        lay = cls()
        off = 0
        for name, bits, kind in entries:
            lay.fields.append(Field(name, bits, kind, off, fxp_group_for(name)))
            off += bits // 8
        lay.size = off
        return lay

    def by_name(self, name: str) -> Field:
        for f in self.fields:
            if f.name == name:
                return f
        raise KeyError(name)

    def fxp_groups(self) -> List[str]:
        return sorted({f.fxp_group for f in self.fields if f.fxp_group})


def _fmt(f: Field) -> str:
    if f.kind == "f":
        return "<f"
    if f.bits == 32:
        return "<I" if f.kind == "u" else "<i"
    return "<H" if f.kind == "u" else "<h"


def decode_pdo(layout: PdoLayout, data: bytes, scales: Dict[str, FxpScale], mux_ids=None) -> Dict[str, float]:
    """Return {field_name: engineering value}. Fixed-point fields are scaled; raw ints kept as *_raw too."""
    out: Dict[str, float] = {}
    for f in layout.fields:
        if f.offset + f.bits // 8 > len(data):
            break
        raw = struct.unpack_from(_fmt(f), data, f.offset)[0]
        if f.fxp_group:
            out[f.name + "_raw"] = raw
            sc = scales.get(f.fxp_group)
            out[f.name] = sc.decode(raw) if sc else float("nan")
        else:
            out[f.name] = raw
    mux = out.get("slow_comms__mux")
    if mux is not None:
        mux_id = (int(mux) >> 16) & 0xFFFF
        mux_data = int(mux) & 0xFFFF
        table = MUX_IDS if mux_ids is None else mux_ids          # {} = channel table unknown for this interface
        name = table.get(mux_id, "mux_%d" % mux_id)
        out["slow:" + name + "_raw"] = mux_data
        grp = fxp_group_for(name)
        if grp and grp in scales:
            signed = mux_data - 65536 if mux_data > 32767 else mux_data
            out["slow:" + name] = scales[grp].decode(signed)
        else:
            out["slow:" + name] = mux_data
    return out


def encode_pdo(layout: PdoLayout, values: Dict[str, float], scales: Dict[str, FxpScale]) -> bytes:
    buf = bytearray(layout.size)
    for f in layout.fields:
        v = values.get(f.name, 0)
        if f.fxp_group:
            sc = scales.get(f.fxp_group)
            raw = sc.encode(float(v)) if sc else 0
            struct.pack_into(_fmt(f), buf, f.offset, raw)
        elif f.kind == "f":
            struct.pack_into("<f", buf, f.offset, float(v))
        else:
            struct.pack_into(_fmt(f), buf, f.offset, int(v) & (0xFFFFFFFF if f.bits == 32 else 0xFFFF)
                             if f.kind == "u" else int(v))
    return bytes(buf)


def parse_pdo_mapping(entries: List[int], od_names: Dict[Tuple[int, int], Tuple[str, int]]) -> List[Tuple[str, int, str]]:
    """Turn 0x1A00/0x1600 mapping entries (index<<16 | sub<<8 | bitlen) into (name, bits, kind).

    od_names maps (index, subindex) -> (name, coe_datatype). CoE data types: 0x0003 INT16,
    0x0004 INT32, 0x0006 UINT16, 0x0007 UINT32, 0x0008 REAL32.
    """
    kinds = {0x0003: "i", 0x0004: "i", 0x0006: "u", 0x0007: "u", 0x0008: "f"}
    out = []
    for e in entries:
        idx, sub, bits = (e >> 16) & 0xFFFF, (e >> 8) & 0xFF, e & 0xFF
        name, dtype = od_names.get((idx, sub), ("0x%04X:%02X" % (idx, sub), 0x0006))
        out.append((name, bits, kinds.get(dtype, "u")))
    return out
