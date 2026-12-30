"""Bounded writer for long diagnostic captures; never commands devices."""
from collections import Counter
import hashlib
import json
import os
from pathlib import Path
from queue import Full, Queue
from threading import Lock, Thread


def _encoded(row):
    return (json.dumps(row, ensure_ascii=False, separators=(',', ':'), allow_nan=False)+'\n').encode()


class SegmentedRecorder:
    """One writer, nonblocking enqueue, ordered segments; manifest commits clean close.

    Call close from the owning thread after stopping all producers. A missing
    manifest means interrupted capture; preserve committed segments and .partial.
    """
    def __init__(self, directory, *, capacity=4096, segment_rows=30_000):
        if type(capacity) is not int or type(segment_rows) is not int or min(capacity, segment_rows) < 1:
            raise ValueError('capacity and segment_rows must be positive integers')
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=False)
        self.limit = segment_rows
        self.queue = Queue(maxsize=capacity)
        self.lock = Lock()
        self.counts = {k: Counter() for k in ('attempted', 'dropped', 'written', 'failed')}
        self.peak_queued = 0
        self.error = None
        self.closed = False
        self.summary = None
        self.worker = Thread(target=self._write, name='diagnostic-writer')
        self.worker.start()

    def record(self, source, row):
        with self.lock:
            if self.closed:
                raise RuntimeError('recorder is closed')
            self.counts['attempted'][source] += 1
            try:
                self.queue.put_nowait((source, row))
            except Full:
                self.counts['dropped'][source] += 1
                return False
            self.peak_queued = max(self.peak_queued, self.queue.qsize())
            return True

    def _write(self):
        out = None
        pending = Counter()
        number = count = 0
        digest = hashlib.sha256()
        stopping = False
        try:
            with (self.directory / 'segments.jsonl').open('xb') as index:
                def commit():
                    nonlocal out, number, count, pending
                    if out is None:
                        return
                    out.flush()
                    os.fsync(out.fileno())
                    out.close()
                    partial.replace(final)
                    index.write(_encoded(dict(file=final.name, rows=count, sha256=digest.hexdigest())))
                    index.flush()
                    os.fsync(index.fileno())
                    self.counts['written'].update(pending)
                    pending = Counter()
                    count = 0
                    number += 1
                    out = None

                while True:
                    item = self.queue.get()
                    if item is None:
                        stopping = True
                        commit()
                        return
                    source, row = item
                    pending[source] += 1
                    if out is None:
                        final = self.directory / f'{number:08d}.jsonl'
                        partial = final.with_suffix('.partial')
                        out = partial.open('xb')
                        digest = hashlib.sha256()
                    line = _encoded(dict(source=source, row=row))
                    out.write(line)
                    digest.update(line)
                    count += 1
                    if count == self.limit:
                        commit()
        except (OSError, ValueError, TypeError) as exc:
            self.error = str(exc)
            if out is not None and not out.closed:
                try:
                    out.close()
                except OSError:
                    pass
            # Drain until close. Producers remain nonblocking; all unwritten
            # records will be accounted by subtraction using committed counts.
            while not stopping and self.queue.get() is not None:
                pass

    def close(self, *, metadata=None):
        with self.lock:
            if self.closed:
                raise RuntimeError('recorder is closed')
            self.closed = True
        self.queue.put(None)
        self.worker.join()
        counts = self.counts
        for source, n in counts['attempted'].items():
            counts['failed'][source] = n-counts['dropped'][source]-counts['written'][source]
        summary = dict(version=1, segments_index='segments.jsonl', capacity=self.queue.maxsize,
                       segment_rows=self.limit, peak_queued=self.peak_queued, error=self.error,
                       metadata=metadata or {}, **counts)
        temporary = self.directory / 'manifest.partial'
        with temporary.open('xb') as out:
            out.write(_encoded(summary))
            out.flush()
            os.fsync(out.fileno())
        temporary.replace(self.directory / 'manifest.json')
        self.summary = summary
        return summary


def iter_rows(directory):
    """Yield verified records in segment order, retaining only one segment.

    An index or hash error is fatal; no corrupted segment enters the audit.
    """
    directory = Path(directory)
    manifest = json.loads((directory / 'manifest.json').read_text())
    if manifest['version'] != 1:
        raise ValueError('unsupported segment manifest version')
    for field in ('attempted', 'written', 'dropped', 'failed'):
        if any(source not in manifest['attempted'] or type(n) is not int or n < 0
               for source, n in manifest[field].items()):
            raise ValueError('invalid recorder counts')
    for source, n in manifest['attempted'].items():
        if n != sum(manifest[k].get(source, 0) for k in ('written', 'dropped', 'failed')):
            raise ValueError('recorder counts do not reconcile')
    written = Counter()
    with (directory / 'segments.jsonl').open('rb') as index:
        for number, line in enumerate(index):
            entry = json.loads(line)
            name = f'{number:08d}.jsonl'
            if entry['file'] != name or not 1 <= entry['rows'] <= manifest['segment_rows']:
                raise ValueError(f'invalid segment order: {entry}')
            segment = directory / name
            digest = hashlib.sha256()
            count = 0
            with segment.open('rb') as stream:
                for raw in stream:
                    digest.update(raw)
                    count += 1
            if count != entry['rows'] or digest.hexdigest() != entry['sha256']:
                raise ValueError(f'segment verification failed: {name}')
            with segment.open('rb') as stream:
                for raw in stream:
                    item = json.loads(raw)
                    written[item['source']] += 1
                    yield number, item['source'], item['row']
    if written != Counter(manifest['written']):
        raise ValueError('segment totals disagree with manifest')
