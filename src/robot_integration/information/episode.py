"""One transactional, auditable local dataset per acquisition episode.

No policy output is dispatched. SIGKILL leaves an open (not publishable)
manifest; ordinary exceptions/interruptions mark the episode aborted.
"""
import argparse
import hashlib
import io
import json
from pathlib import Path
import sqlite3
import time

import numpy as np

from .openrail_observation import CAMERA_ROLES, openrail_observation, timing_evidence

_SCHEMA = '''
CREATE TABLE manifest (id INTEGER PRIMARY KEY CHECK(id=1), metadata TEXT NOT NULL,
    lifecycle TEXT NOT NULL CHECK(lifecycle IN ('open','complete','aborted')), terminal TEXT);
CREATE TABLE samples (id INTEGER PRIMARY KEY, observed_ns INTEGER NOT NULL UNIQUE,
    timing TEXT NOT NULL, payload BLOB NOT NULL, sha256 TEXT NOT NULL);
CREATE TABLE rejected (id INTEGER PRIMARY KEY, evaluated_ns INTEGER NOT NULL, reasons TEXT NOT NULL);
CREATE TABLE inference (id INTEGER PRIMARY KEY, sample_id INTEGER REFERENCES samples(id) NOT NULL,
    started_ns INTEGER NOT NULL, finished_ns INTEGER, state TEXT NOT NULL,
    model TEXT NOT NULL, request TEXT NOT NULL, payload BLOB, sha256 TEXT, error TEXT);
'''


def _json(value):
    return json.dumps(value, ensure_ascii=False, sort_keys=True, allow_nan=False)


def _encode(arrays):
    buffer = io.BytesIO()
    converted = {key: np.asarray(value) for key, value in arrays.items()}
    if not converted or any(x.dtype.kind not in 'buif' or not np.isfinite(x).all() for x in converted.values()):
        raise ValueError('payload must contain finite numeric arrays')
    np.savez(buffer, **converted)
    payload = buffer.getvalue()
    return payload, hashlib.sha256(payload).hexdigest()


def _decode(payload, digest):
    if hashlib.sha256(payload).hexdigest() != digest:
        raise ValueError('payload SHA256 mismatch')
    with np.load(io.BytesIO(payload), allow_pickle=False) as content:
        return {key: content[key] for key in content.files}


class Episode:
    def __init__(self, directory, *, software_version, camera_parameters, camera_roles=None):
        if not software_version or not isinstance(camera_parameters, dict) or not camera_parameters:
            raise ValueError('software version and supplied camera parameters are required')
        camera = _json(camera_parameters)
        devices = CAMERA_ROLES if camera_roles is None else camera_roles.names()
        if len(devices) != 3 or len(set(devices)) != 3:
            raise ValueError('episode requires three distinct camera roles')
        self.camera_roles = camera_roles
        metadata = _json(dict(schema=1, software_version=software_version, camera_parameters=json.loads(camera),
                              camera_bindings=dict(zip(CAMERA_ROLES, devices)),
                              camera_parameters_sha256=hashlib.sha256(camera.encode()).hexdigest(),
                              started_ns=time.monotonic_ns()))
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=False)
        self.path = self.directory / 'episode.sqlite3'
        self.db = sqlite3.connect(self.path)
        self.db.execute('PRAGMA foreign_keys=ON')
        self.db.execute('PRAGMA synchronous=FULL')
        self.db.executescript(_SCHEMA)
        with self.db:
            self.db.execute("INSERT INTO manifest VALUES(1, ?, 'open', NULL)", (metadata,))
        self.last_ns = -1
        self.closed = False

    def __enter__(self):
        return self

    def __exit__(self, exc, value, _trace):
        self.close(reason=None if exc is None else f'{exc.__name__}: {value}')

    def close(self, *, reason=None):
        if self.closed:
            return
        try:
            with self.db:
                incomplete = self.db.execute("SELECT count(*) FROM inference WHERE state != 'complete'").fetchone()[0]
                samples = self.db.execute('SELECT count(*) FROM samples').fetchone()[0]
                reason = reason or ('unfinished or failed inference' if incomplete else None) or ('empty episode' if not samples else None)
                self.db.execute('UPDATE manifest SET lifecycle=?, terminal=? WHERE id=1',
                    ('aborted' if reason else 'complete', _json(dict(reason=reason, finished_ns=time.monotonic_ns()))))
        finally:
            self.db.close()
            self.closed = True

    def record(self, sample):
        sample_id, _ = self._record(sample)
        return sample_id

    def record_and_infer(self, sample, policy, *, model, request=None):
        """Archive the input, then infer from memory without reading the BLOB back.

        The policy receives borrowed read-only arrays. No output is dispatched.
        Rejected inputs return (None, None) without calling the policy.
        """
        metadata = self._inference_metadata(model, request)
        sample_id, observation = self._record(sample)
        if sample_id is None:
            return None, None
        assert observation is not None
        inputs = {}
        for key, value in observation.items():
            if isinstance(value, np.ndarray):
                value = value.view()
                value.flags.writeable = False
            inputs[key] = value
        return sample_id, self._run_inference(sample_id, inputs, policy, model, metadata)

    def _record(self, sample):
        observation = sample.observation
        payload = openrail_observation(observation, camera_roles=self.camera_roles)
        if payload is None or payload['ref_timestamp'] <= self.last_ns:
            reasons = sample.reasons or (('not_business_valid',) if payload is None else ('non_advancing_reference',))
            with self.db:
                self.db.execute('INSERT INTO rejected(evaluated_ns,reasons) VALUES(?,?)', (time.monotonic_ns(), _json(reasons)))
            return None, None
        ref = payload['ref_timestamp']
        encoded, sha = _encode({key: value for key, value in payload.items() if key != 'ref_timestamp'})
        with self.db:
            row = self.db.execute('INSERT INTO samples(observed_ns,timing,payload,sha256) VALUES(?,?,?,?)',
                                  (ref, _json(timing_evidence(observation, camera_roles=self.camera_roles)), encoded, sha))
        self.last_ns = ref
        return row.lastrowid, payload

    @staticmethod
    def _inference_metadata(model, request):
        if not isinstance(model, str) or not model:
            raise ValueError('model/version identifier is required')
        return _json({} if request is None else request)

    def infer(self, sample_id, policy, *, model, request=None):
        """Replay a persisted observation through an injected read-only policy."""
        metadata = self._inference_metadata(model, request)
        row = self.db.execute('SELECT observed_ns,payload,sha256 FROM samples WHERE id=?', (sample_id,)).fetchone()
        if row is None:
            raise ValueError('inference must reference a recorded observation')
        ref, encoded, sha = row
        observation = _decode(encoded, sha)
        observation['ref_timestamp'] = ref
        return self._run_inference(sample_id, observation, policy, model, metadata)

    def _run_inference(self, sample_id, observation, policy, model, metadata):
        with self.db:
            job = self.db.execute("INSERT INTO inference(sample_id,started_ns,state,model,request) VALUES(?,?,'pending',?,?)",
                                  (sample_id, time.monotonic_ns(), model, metadata)).lastrowid
        try:
            output = policy(observation, json.loads(metadata))
            encoded, sha = _encode(output)
        except BaseException as exc:
            with self.db:
                self.db.execute("UPDATE inference SET finished_ns=?,state='failed',error=? WHERE id=?",
                                (time.monotonic_ns(), type(exc).__name__, job))
            raise
        with self.db:
            self.db.execute("UPDATE inference SET finished_ns=?,state='complete',payload=?,sha256=? WHERE id=?",
                            (time.monotonic_ns(), encoded, sha, job))
        return output


def verify(directory):
    path = (Path(directory) / 'episode.sqlite3').resolve()
    from contextlib import closing
    with closing(sqlite3.connect(path.as_uri()+'?mode=ro', uri=True)) as db:
        if db.execute('PRAGMA integrity_check').fetchall() != [('ok',)] or db.execute('PRAGMA foreign_key_check').fetchone():
            raise ValueError('SQLite integrity/foreign-key failure')
        metadata, lifecycle, terminal = db.execute('SELECT metadata,lifecycle,terminal FROM manifest WHERE id=1').fetchone()
        metadata = json.loads(metadata)
        camera = _json(metadata['camera_parameters']).encode()
        if hashlib.sha256(camera).hexdigest() != metadata['camera_parameters_sha256']:
            raise ValueError('camera parameter SHA256 mismatch')
        first = last = None
        samples = 0
        for ns, timing, payload, sha in db.execute('SELECT observed_ns,timing,payload,sha256 FROM samples ORDER BY id'):
            if last is not None and ns <= last:
                raise ValueError('non-increasing observation clock')
            first = ns if first is None else first
            last = ns
            evidence = json.loads(timing)
            arrays = _decode(payload, sha)
            points = evidence['timing']
            grippers = evidence['grippers']
            errors = evidence['arm_errors']
            cameras = {key for key in arrays if key.startswith('cam.')}
            expected = {'camera.' + key[4:] for key in cameras} | {
                'camera.' + key[6:] + '.depth' for key in arrays if key.startswith('depth.')} | {
                prefix + '.' + side for prefix in ('arm', 'gripper') for side in ('left', 'right')}
            if (arrays['obs.state'].shape != (16,) or arrays['obs.velocity'].shape != (14,) or
                    cameras != {'cam.' + role for role in CAMERA_ROLES} or
                    evidence['camera_bindings'] != metadata['camera_bindings'] or
                    set(points) != expected or any(p['reused'] for p in points.values()) or
                    set(grippers) != {'left', 'right'} or any(g['initialization_state'] != 1 for g in grippers.values()) or
                    set(errors) != {'left', 'right'} or any(errors.values())):
                raise ValueError('invalid business observation')
            samples += 1
        complete = failed = pending = 0
        for started, finished, state, payload, sha in db.execute('SELECT started_ns,finished_ns,state,payload,sha256 FROM inference'):
            if state == 'complete' and finished >= started:
                _decode(payload, sha)
                complete += 1
            elif state == 'failed' and finished >= started:
                failed += 1
            elif state == 'pending' and finished is None:
                pending += 1
            else:
                raise ValueError('invalid inference record')
        rejects = db.execute('SELECT count(*) FROM rejected').fetchone()[0]
    return dict(lifecycle=lifecycle, terminal=None if terminal is None else json.loads(terminal), metadata=metadata,
                samples=samples, rejected=rejects, first_observation_ns=first, last_observation_ns=last,
                inference_complete=complete, inference_failed=failed, inference_pending=pending,
                usable=lifecycle == 'complete' and samples > 0 and not failed and not pending)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('episode', type=Path)
    report = verify(parser.parse_args().episode)
    print(_json(report))
    raise SystemExit(int(not report['usable']))
