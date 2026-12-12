"""Seal every D row, including a terminal exception before streaming emit."""
import hashlib
import json
import os


def finalize_samples(directory, rows, *, canonical_link=True):
    canonical=directory/'samples.jsonl';stream=directory/'samples-stream.jsonl'
    if canonical.exists():canonical.rename(stream)
    finalized=directory/'samples-finalized.jsonl'
    payload=''.join(json.dumps(row)+'\n' for row in rows).encode()
    with finalized.open('xb') as f:f.write(payload)
    if canonical_link:os.link(finalized,canonical)
    return dict(canonical_source=finalized.name,all_in_memory_rows=len(rows),
                sha256=hashlib.sha256(payload).hexdigest(),streaming_archive=stream.name if stream.exists() else None,
                terminal_error_rows_preserved=True,canonical_link=canonical_link)
