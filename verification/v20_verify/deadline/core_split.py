"""Optional Win64 physical-core partition for a single isolated replay."""
import ctypes as ct
import struct
import sys


# SYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX with RelationProcessorCore and
# one GROUP_AFFINITY. Reject other groups instead of guessing global CPU IDs.
CORE = struct.Struct("<IIBB20xHQH6x")
NORMAL = 0x20
PRIORITIES = (0x40, 0x4000, NORMAL)  # IDLE, BELOW_NORMAL, NORMAL


def require(ok, reason):
    if not ok:
        raise ValueError("split_cores_" + reason)


def ids(mask):
    require(type(mask) is int and 0 < mask < 1 << 64, "bad_mask")
    return [i for i in range(64) if mask & (1 << i)]


def decode(raw, system):
    """Return (efficiency class, full physical sibling mask) for every active core."""
    require(0 < len(raw) <= 64 * CORE.size and len(raw) % CORE.size == 0, "record_size")
    cores, seen = [], 0
    for kind, size, flags, rank, count, mask, group in CORE.iter_unpack(raw):
        require(kind == 0 and size == CORE.size and count == 1 and group == 0,
                "unsupported_layout")
        require(mask and not (mask & seen), "overlapping_or_empty_core")
        require(mask.bit_count() == 1 or flags & 1, "ambiguous_siblings")
        cores.append((rank, mask))
        seen |= mask
    require(seen == system, "system_mask_mismatch")
    return cores


def topology():
    """Read the process mask and topology. Never change the calling process here."""
    require(sys.platform == "win32" and ct.sizeof(ct.c_void_p) == 8, "requires_win64")
    k = ct.WinDLL("kernel32", use_last_error=True)
    ptr, dword, mask = ct.c_void_p, ct.c_uint32, ct.c_size_t
    k.GetActiveProcessorGroupCount.argtypes = []
    k.GetActiveProcessorGroupCount.restype = ct.c_uint16
    require(k.GetActiveProcessorGroupCount() == 1, "multiple_groups")
    k.GetCurrentProcess.argtypes = []
    k.GetCurrentProcess.restype = ptr
    k.GetProcessAffinityMask.argtypes = [ptr, ct.POINTER(mask), ct.POINTER(mask)]
    k.GetProcessAffinityMask.restype = ct.c_int
    allowed, system = mask(), mask()
    if not k.GetProcessAffinityMask(k.GetCurrentProcess(), ct.byref(allowed), ct.byref(system)):
        raise ct.WinError(ct.get_last_error())
    query = k.GetLogicalProcessorInformationEx
    query.argtypes = [ct.c_int, ptr, ct.POINTER(dword)]
    query.restype = ct.c_int
    size = dword()
    require(not query(0, None, ct.byref(size)) and ct.get_last_error() == 122,
            "topology_size_query")
    require(0 < size.value <= CORE.size * 64, "topology_size")
    buf = ct.create_string_buffer(size.value)
    if not query(0, buf, ct.byref(size)):
        raise ct.WinError(ct.get_last_error())
    require(size.value == len(buf), "topology_changed")
    return decode(buf.raw, system.value), allowed.value


def partition(cores, allowed):
    """Alternate the fastest four eligible cores. LIVE gets the fifth and all others."""
    original = ids(allowed)
    visible = sorted(((rank, mask, mask & allowed) for rank, mask in cores if mask & allowed),
                     key=lambda x: (-x[0], x[1] & -x[1]))
    require(len(visible) >= 5, "need_five_physical_cores")
    rows, host, child, seen = [], 0, 0, 0
    for index, (rank, mask, permitted) in enumerate(visible):
        require(not (seen & mask), "shared_physical_core")
        seen |= mask
        geometry = index in (1, 3)
        if geometry:
            child |= permitted
        else:
            host |= permitted
        rows.append(dict(siblings=ids(mask), permitted=ids(permitted), efficiency_class=rank,
                         owner="geometry" if geometry else "live"))
    require(not (host & child) and (host | child) == allowed, "affinity_partition")
    return dict(original=original, live=ids(host), geometry=ids(child), group=0, physical=rows)


def snapshot(proc, cpus, priority):
    actual, current = sorted(proc.cpu_affinity()), int(proc.nice())
    require(actual == cpus, "affinity_mismatch")
    require(current in PRIORITIES and current == priority, "priority_mismatch")
    return dict(cores=actual, priority=current)


class Binding:
    """Register before spawn, narrow the parent only after verified child readiness."""

    def __init__(self, parent, plan, foreground):
        self.parent, self.plan = parent, plan
        self.prior = int(parent.nice())
        self.expected = NORMAL if foreground else self.prior
        self.foreground = foreground
        self.changed = False
        self.audit = dict(plan=plan, initial=snapshot(parent, plan["original"], self.prior))

    def spawn_cpus(self):
        # Preflight may take much longer than the replay. Do not send an old
        # topology selection if the inherited allocation has since changed.
        require(not self.changed, "already_bound")
        snapshot(self.parent, self.plan["original"], self.prior)
        return list(self.plan["geometry"])

    def bind(self, child, ready):
        require(not self.changed and ready["threads"] == 1, "unexpected_ready")
        snapshot(self.parent, self.plan["original"], self.prior)
        self.child = child
        self.child_priority = ready["priority"]
        require(not self.foreground or self.child_priority == NORMAL, "foreground_priority")
        actual = snapshot(child, self.plan["geometry"], self.child_priority)
        require(actual["cores"] == sorted(ready["cores"]), "wrong_ready_mask")
        self.audit["child_ready"] = actual
        # An OS call may have applied a mask even if the subsequent read fails.
        self.changed = True
        self.parent.cpu_affinity(self.plan["live"])
        snapshot(self.parent, self.plan["live"], self.prior)

    def verify(self):
        require(self.changed, "not_bound")
        return dict(live=snapshot(self.parent, self.plan["live"], self.expected),
                    geometry=snapshot(self.child, self.plan["geometry"], self.child_priority))

    def restore(self):
        if self.changed:
            self.parent.cpu_affinity(self.plan["original"])
            self.audit["restored"] = snapshot(self.parent, self.plan["original"], self.prior)
            self.changed = False


if __name__ == "__main__":
    import json
    print(json.dumps(partition(*topology()), sort_keys=True))
