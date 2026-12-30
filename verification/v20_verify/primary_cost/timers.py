"""Local CPython events for one synchronous call. No replacements or line tracing."""
from contextlib import contextmanager
import sys
from time import perf_counter_ns as clock


@contextmanager
def observe(**functions):
    m = sys.monitoring
    e = m.events
    tool = next((i for i in (3, 4) if m.get_tool(i) is None), None)
    if tool is None:
        raise RuntimeError("no_free_monitoring_slot")
    names = {f.__code__: k for k, f in functions.items()}
    stack, calls = [], []

    def enter(code, offset):
        stack.append((names[code], clock()))

    def leave(code, offset, result):
        end = clock()
        name, start = stack.pop()
        if names[code] != name:
            raise RuntimeError("lost_monitor_event")
        parent = stack[-1][0] if stack else None
        failed = isinstance(result, BaseException)
        reason = (str(result)[:90] or "refused") if failed else None
        # Only the small, ordered nominee list is required after measurement.
        calls.append((name, parent, end-start, reason,
                      result if name == "hypotheses" and not failed else None))

    def unwind(code, offset, exc):
        if code in names:
            leave(code, offset, exc)

    callbacks = {e.PY_START: enter, e.PY_RETURN: leave, e.PY_UNWIND: unwind}
    m.use_tool_id(tool, "primary_cost")
    try:
        for event, callback in callbacks.items():
            m.register_callback(tool, event, callback)
        for code in names:
            m.set_local_events(tool, code, e.PY_START | e.PY_RETURN)
        m.set_events(tool, e.PY_UNWIND)
        yield calls
        if stack:
            raise RuntimeError("unfinished_monitor_event")
    finally:
        m.set_events(tool, 0)
        for code in names:
            m.set_local_events(tool, code, 0)
        for event in callbacks:
            m.register_callback(tool, event, None)
        m.free_tool_id(tool)
