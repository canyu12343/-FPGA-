"""Offline owner-side state machine for bounded same-burst rim evaluation.

The caller has already admitted the immutable 8 exposures through the station.
These scalar guards add stale-work protection only. There is no proposal
selector, camera, image decoder, approval route or model publication here.
"""
from dataclasses import dataclass

U32, U64 = (1 << 32)-1, (1 << 64)-1


@dataclass(frozen=True)
class Window:
    # Controller serial, continuity, receive generation, slot request number,
    # parallel channel sequence and evidence slab CRC. All are owner supplied.
    scope: tuple
    # Frame number, 27 MHz tick, packed CRC, left CRC, right CRC.
    stamps: tuple

    def check(self):
        if (type(self.scope) is not tuple or len(self.scope) != 6
                or any(type(k) is not int or k < 0 for k in self.scope)
                or type(self.stamps) is not tuple or len(self.stamps) != 8):
            raise ValueError("window")
        for row in self.stamps:
            if (type(row) is not tuple or len(row) != 5 or
                    any(type(k) is not int or not 0 <= k <= cap
                        for k, cap in zip(row, (U32, U64, U32, U32, U32)))):
                raise ValueError("stamp")
        for a, b in zip(self.stamps, self.stamps[1:]):
            ticks = (b[1]-a[1]) & U64
            if (b[0]-a[0]) & U32 != 1 or not 630450 < ticks < 654750:
                raise ValueError("discontinuity")
        if any(len({r[i] for r in self.stamps}) != 8 for i in (2, 3, 4)):
            raise ValueError("replay")


@dataclass(frozen=True)
class Ticket:
    window: Window
    lane: str
    index: int


class Split:
    """One serial producer, two existing helpers. No extra worker or queue.

    The lid helper can take a row only after returning its original result.
    A row is either evaluated once or the entire batch is retired. The caller
    passes the *current* owner's window at each dispatch, reply and join.
    A stopped or expired owner must pass None. Never call from a worker.
    """

    def __init__(self, window, candidates):
        window.check()
        self.window = window
        self.rows = iter(candidates)
        self.inflight = {}
        self.answers = {}
        self.issued = 0
        self.exhausted = self.stopped = self.joined = self.lid_ready = False

    def cancel(self):
        self.stopped = True
        self.answers.clear()
        self.rows = None
        # Keep the leases until the correct replies have drained.

    @property
    def drained(self):
        return self.lid_ready and not self.inflight

    def _owner(self, current):
        if type(current) is not Window or self.window != current:
            self.cancel()
        return not self.stopped and not self.joined

    def _protocol(self, ok):
        if not ok:
            self.cancel()
            raise RuntimeError("reply protocol")

    def lid_done(self, window, current, *, ok):
        self._protocol(window == self.window and not self.lid_ready)
        self.lid_ready = True
        if not self._owner(current) or ok is not True:
            self.cancel()

    def take(self, lane, current):
        if not self._owner(current) or self.exhausted:
            return None
        self._protocol(lane in ("rim", "lid") and lane not in self.inflight)
        if lane == "lid" and not self.lid_ready:
            return None
        try:
            row = next(self.rows)
        except StopIteration:
            self.exhausted = True
            self.rows = None
            return None
        except BaseException:
            self.cancel()
            raise
        if not self._owner(current):
            return None
        # fast_rim yields at most three rows per mode and at most four modes.
        # A changed producer contract must not silently truncate competition.
        self._protocol(self.issued < 12)
        ticket = Ticket(self.window, lane, self.issued)
        self.issued += 1
        self.inflight[lane] = ticket
        return ticket, row

    def next_pair(self, current):
        """Call only between local fits. Never block for an idle helper.

        Generate the local row first. There is no dedicated producer thread.
        If the helper is already idle, reserve at most one additional row.
        """
        local = self.take("rim", current)
        extra = None
        if local is not None and self.lid_ready and "lid" not in self.inflight:
            try:
                extra = self.take("lid", current)
            except BaseException:
                # Not yet given to the local evaluator.
                del self.inflight["rim"]
                raise
            if self.stopped:
                del self.inflight["rim"]
                return None, None
        return local, extra

    def complete(self, ticket, current, status, value=None):
        self._protocol(type(ticket) is Ticket and type(ticket.index) is int
                       and type(ticket.lane) is str and self.inflight.get(ticket.lane) == ticket)
        del self.inflight[ticket.lane]
        if not self._owner(current) or status == "retired":
            self.cancel()
            return
        # "skip" is solely the old per-row measure.NUMERIC refusal.
        # All other errors abort. No missing row counts as a rejection.
        self._protocol((status == "hit" and value is not None) or
                       (status == "skip" and value is None))
        self.answers[ticket.index] = value

    def finish(self, current):
        if not self._owner(current) or not self.exhausted or not self.drained:
            return None
        self._protocol(len(self.answers) == self.issued)
        hits = [self.answers[i] for i in range(self.issued) if self.answers[i] is not None]
        self.joined = True
        self.answers.clear()
        return hits
