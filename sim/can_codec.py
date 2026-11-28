"""CAN frame codec (CAN-2, CAN-5): roadmap section 5.2. Little-endian, classic CAN, 11-bit IDs.

  0x100 plant state   (bridge -> ECU, 1 ms, DLC 8): theta, theta_dot, x, x_dot as int16
  0x200 actuator      (ECU -> bridge, 1 ms, DLC 4): force int16 [1 mN/LSB], alive counter u8, checksum u8
  0x700 ECU fault     (ECU -> bridge, on event, DLC 8): code u8, task id u8, fault count u16, time [us] u32
Checksum of 0x200 = b0 ^ b1 ^ b2 ^ 0xA5 (b0, b1 = force bytes, b2 = alive counter).
"""
import math
import struct
from dataclasses import dataclass

ID_PLANT_STATE = 0x100
ID_ACTUATOR = 0x200
ID_FAULT = 0x700

# physical units per LSB (cover +/-3.27 rad, 32.7 rad/s, 3.27 m, 32.7 m/s, 32.7 N)
SCALE_THETA = 1e-4
SCALE_THETA_DOT = 1e-3
SCALE_X = 1e-4
SCALE_X_DOT = 1e-3
SCALE_FORCE = 1e-3
CHECKSUM_SEED = 0xA5

FAULT_STALE_SAMPLE, FAULT_MPU, FAULT_HI_DEADLINE, FAULT_SAFE_STATE, FAULT_HI_OVERRUN = 1, 2, 3, 4, 5

INT16_MIN, INT16_MAX = -32768, 32767


def to_int16(value, scale):
    """Round to the nearest LSB and saturate to int16. NaN or inf is a bug upstream: raise."""
    if not math.isfinite(value):
        raise ValueError(f"cannot encode {value!r}")
    return max(INT16_MIN, min(INT16_MAX, int(round(value / scale))))


def quantise(value, scale):
    """The value as the CAN link will carry it (still in physical units)."""
    return to_int16(value, scale) * scale


# ---------------------------------------------------------------- 0x100
def encode_0x100(state):
    """state: anything with theta, theta_dot, x, x_dot (e.g. PlantState) or a 4-tuple in that order."""
    th, thd, x, xd = state.as_tuple() if hasattr(state, "as_tuple") else tuple(state)
    return struct.pack("<hhhh", to_int16(th, SCALE_THETA), to_int16(thd, SCALE_THETA_DOT),
                       to_int16(x, SCALE_X), to_int16(xd, SCALE_X_DOT))


def decode_0x100(data):
    if len(data) != 8:
        raise ValueError(f"0x100 needs DLC 8, got {len(data)}")
    th, thd, x, xd = struct.unpack("<hhhh", bytes(data))
    return (th * SCALE_THETA, thd * SCALE_THETA_DOT, x * SCALE_X, xd * SCALE_X_DOT)


# ---------------------------------------------------------------- 0x200
def checksum_0x200(b0, b1, b2):
    return b0 ^ b1 ^ b2 ^ CHECKSUM_SEED


def encode_0x200(force_n, alive):
    raw = struct.pack("<hB", to_int16(force_n, SCALE_FORCE), alive & 0xFF)
    return raw + bytes([checksum_0x200(*raw)])


@dataclass(frozen=True)
class Actuator:
    force_n: float
    alive: int
    checksum_ok: bool


def decode_0x200(data):
    if len(data) != 4:
        raise ValueError(f"0x200 needs DLC 4, got {len(data)}")
    force, alive, chk = struct.unpack("<hBB", bytes(data))
    return Actuator(force * SCALE_FORCE, alive, chk == checksum_0x200(data[0], data[1], data[2]))


class ActuatorChecker:
    """The bridge's side of CAN-5: verify checksum and alive counter of every 0x200 frame and count errors.
    A frame with a bad checksum or the wrong length is dropped (accept() returns None).
    An alive-counter jump is counted but the frame is still used (its content is intact)."""

    def __init__(self):
        self.frames = 0
        self.checksum_errors = 0
        self.length_errors = 0
        self.alive_errors = 0
        self._last_alive = None

    def accept(self, data):
        self.frames += 1
        try:
            act = decode_0x200(data)
        except ValueError:
            self.length_errors += 1
            return None
        if not act.checksum_ok:
            self.checksum_errors += 1
            return None
        if self._last_alive is not None and act.alive != (self._last_alive + 1) & 0xFF:
            self.alive_errors += 1
        self._last_alive = act.alive
        return act

    @property
    def errors(self):
        return self.checksum_errors + self.length_errors + self.alive_errors


# ---------------------------------------------------------------- 0x700
@dataclass(frozen=True)
class Fault:
    code: int
    task_id: int
    count: int
    time_us: int


def encode_0x700(code, task_id, count, time_us):
    return struct.pack("<BBHI", code & 0xFF, task_id & 0xFF, count & 0xFFFF, time_us & 0xFFFFFFFF)


def decode_0x700(data):
    if len(data) != 8:
        raise ValueError(f"0x700 needs DLC 8, got {len(data)}")
    return Fault(*struct.unpack("<BBHI", bytes(data)))
