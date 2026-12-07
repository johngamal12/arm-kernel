import sys, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
from renode_link import Renode, CanGatewayClient, free_port
from can_gateway_selftest import setup_text, ROOT

gw = free_port()
with Renode(sys.argv[1], ROOT, setup_text(gw)) as rn:
    can = CanGatewayClient(gw)
    def per_call(fn, n=1000):
        fn(); t0 = time.perf_counter()
        for _ in range(n): fn()
        return (time.perf_counter() - t0) / n * 1000
    run   = per_call(lambda: rn.cmd('emulation RunFor "0.000100"'))
    read  = per_call(lambda: rn.read_u32(0x08000000))
    drain = per_call(can.drain)
    print(f"run {run:.2f} ms, read {read:.2f} ms, drain {drain:.2f} ms, sub-step {run+read+drain:.2f} ms (budget 3 ms)")
    can.close()
