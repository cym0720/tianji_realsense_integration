"""Measure the existing OpenRAIL worker stream, without another hardware reader."""
from collections import Counter
import json
import time


class ObserveWindow:
    def __init__(self, seconds=15, clock=time.monotonic):
        self.clock, self.seconds = clock, seconds
        self._reset(clock())

    def _reset(self, now):
        self.start = now
        self.counts = Counter()
        self.frames = {}
        self.sources = {}

    def record(self, result):
        now = self.clock()
        obs = result.observation
        if obs is None:
            # Poll retries are not dropped frames. Keep separate from frame counts.
            for reason in result.reasons:
                self.counts['poll:'+reason] += 1
        else:
            self.counts['evaluated'] += 1
            self.counts['accepted'] += int(obs.business_valid)
            for name,point in obs.timing.items():
                if point.reused:
                    self.counts['reuse:'+name] += 1
                key = (point.generation,point.data_epoch,point.frame_number if point.frame_number is not None else point.source_ns)
                self.sources.setdefault(name,set()).add(key)
                if point.frame_number is not None:
                    self.frames.setdefault(name,[]).append(key)
        if now-self.start < self.seconds:
            return None
        spans = {k:seq[-1][2]-seq[0][2]+1 for k,seq in self.frames.items()
                 if seq[0][:2] == seq[-1][:2] and seq[-1][2] >= seq[0][2]}
        summary = dict(seconds=round(now-self.start,3), counts=dict(self.counts),
                       distinct={k:len(v) for k,v in self.sources.items()}, frame_span=spans)
        self._reset(now)
        print('TIANJI_OBSERVE_WINDOW',json.dumps(summary,sort_keys=True),flush=True)
        return summary
