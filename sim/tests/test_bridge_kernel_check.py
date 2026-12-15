"""sim.bridge.check_kernel: what the kernel's counters must say at the end of a kernel run (Phase 4/5), including the negative control."""
from types import SimpleNamespace

from sim.bridge import check_kernel

GOOD = dict(k_miss_total=0, k_aborted_total=0, k_dropped_total=0, port_mm_count=0, k_loadB_seq=2500, k_canary_free=0xC0FFEE01,
            k_canary_stack=0xC0FFEE02, k_srp_errors=0, k_ctrl_jobs=10000, k_loadA_jobs=4000, k_loadB_jobs=2500, k_tlm_jobs=1000)


def args(**kw):
    base = dict(kernel=3, mpu=False, inject_faults=False, seconds=10.0)
    base.update(kw)
    return SimpleNamespace(**base)


def test_not_a_kernel_run_is_not_checked():
    assert check_kernel({}, args(kernel=None)) == ([], None)


def test_clean_run_passes_and_any_miss_or_abort_fails():
    assert check_kernel(GOOD, args())[0] == []
    assert check_kernel(dict(GOOD, k_miss_total=1), args())[0]
    assert check_kernel(dict(GOOD, k_aborted_total=1), args())[0]
    assert check_kernel(dict(GOOD, k_dropped_total=2), args())[0]
    assert check_kernel(dict(GOOD, k_srp_errors=1), args())[0]


def test_mpu_run_with_faults_one_fault_and_one_abort_per_illegal_access():
    # load B started 2500 jobs: illegal accesses at jobs 50, 300, ..., 2300 = 10
    ok = dict(GOOD, port_mm_count=10, k_aborted_total=10, k_loadB_jobs=2490)
    assert check_kernel(ok, args(mpu=True, inject_faults=True))[0] == []
    assert check_kernel(dict(ok, port_mm_count=9), args(mpu=True, inject_faults=True))[0]            # a write got through unnoticed
    assert check_kernel(dict(ok, k_canary_free=0xBAD1BAD1), args(mpu=True, inject_faults=True))[0]   # canary overwritten
    assert check_kernel(dict(ok, k_aborted_total=3), args(mpu=True, inject_faults=True))[0]          # the kernel did not kill the job
    assert check_kernel(dict(ok, k_miss_total=1), args(mpu=True, inject_faults=True))[0]             # the control loop noticed


def test_negative_control_without_mpu_the_writes_must_succeed():
    nompu = dict(GOOD, k_canary_free=0xBAD1BAD1, k_canary_stack=0xBAD0BAD0)
    assert check_kernel(nompu, args(inject_faults=True))[0] == []
    assert check_kernel(dict(nompu, port_mm_count=1), args(inject_faults=True))[0]                    # a fault without the MPU is impossible
    assert check_kernel(GOOD, args(inject_faults=True))[0]                                            # canaries intact: the check would be blind


def test_run_too_short_to_inject_is_refused():
    short = dict(GOOD, k_loadB_seq=40)
    assert check_kernel(short, args(mpu=True, inject_faults=True, seconds=10.0))[0]
