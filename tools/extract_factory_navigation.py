"""Extract byte-identical original Count=3/7 blocks for a C reference harness.
Never edits the reference tree. Fail closed if the source boundaries change.
"""
import hashlib
import json
from pathlib import Path
import sys

source, output = map(Path, sys.argv[1:3])
raw = source.read_bytes()
markers = [b'\t\tif (Count == 3)', b'\t\tif (Count == 7)', '\t\t/*定时中断超时判断*/'.encode('utf-8')]
if any(raw.count(m) != 1 for m in markers):
    raise SystemExit('Factory navigation source boundary changed; review extraction')
start, middle, end = [raw.index(m) for m in markers]
if not start < middle < end: raise SystemExit('Factory phase order changed')
body = raw[start:end]
output.parent.mkdir(parents=True, exist_ok=True)
output.write_bytes(body)
output.with_suffix('.json').write_text(json.dumps(dict(source=str(source),source_sha256=hashlib.sha256(raw).hexdigest(),
    extracted_sha256=hashlib.sha256(body).hexdigest(),byte_start=start,byte_end=end,
    scope='Original Count=3/7 blocks only; excludes ISR dispatch, radio, IMU conversion, inner loops and hardware'),indent=2),encoding='utf-8')
