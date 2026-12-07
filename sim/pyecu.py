"""A pure-Python stand-in for the M7 reference controller, behind the same small interface the bridge uses for the
real firmware in Renode (sim/renode_ecu.py). Used for dry runs of the bridge and for its tests.

Interface (the 'ECU link'):
    run_for_us(n)            advance the ECU by n microseconds of virtual time
    tx_count() -> int        frames the ECU has sent so far (the firmware's g_can_tx_count)
    inject(can_id, data, ext=False)    deliver a frame to the ECU (only called while it is paused)
    drain() -> [(t_us, can_id, ext, data)]   frames the ECU sent since the last call, with their virtual time
    audit(t_us) -> (ok, text) | None         optional check that the ECU's own clock agrees with the bridge
    diagnostics() -> dict                    optional counters for the summary
    close()
Same law, scales and frame layout as CM7/Core/Src/ecu_ref_ctrl.c."""
from sim import can_codec as cc
from tools.lqr_design import Params, design


class PythonEcu:
    RESPONSE_US = 10        # the real firmware answers within a few microseconds of being given a frame

    def __init__(self, params=Params()):
        d = design(params)
        self._k = tuple(float(v) for v in d.K)
        self._lim = params.force_limit
        self.t_us = 0
        self._inbox, self._outbox = [], []
        self._tx = 0
        self._alive = 0
        self.rx_frames = self.rx_ignored = 0

    def run_for_us(self, n):
        for t_in, can_id, ext, data in self._inbox:
            if can_id != cc.ID_PLANT_STATE or ext or len(data) != 8:
                self.rx_ignored += 1
                continue
            self.rx_frames += 1
            s = cc.decode_0x100(data)
            f = max(-self._lim, min(self._lim, -sum(k * v for k, v in zip(self._k, s))))
            self._outbox.append((t_in + self.RESPONSE_US, cc.ID_ACTUATOR, False, cc.encode_0x200(f, self._alive)))
            self._alive = (self._alive + 1) & 0xFF
            self._tx += 1
        self._inbox.clear()
        self.t_us += n

    def tx_count(self):
        return self._tx

    def inject(self, can_id, data, ext=False):
        self._inbox.append((self.t_us, can_id, ext, bytes(data)))

    def drain(self):
        out, self._outbox = self._outbox, []
        return out

    def audit(self, t_us):
        return None

    def diagnostics(self):
        return {"rx_frames": self.rx_frames, "rx_ignored": self.rx_ignored}

    def close(self):
        pass
