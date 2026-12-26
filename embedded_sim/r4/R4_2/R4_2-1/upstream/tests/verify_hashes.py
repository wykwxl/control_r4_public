"""Verify every package payload file; SHA256SUMS cannot include its own hash."""
from pathlib import Path
import hashlib,json
ROOT=Path(__file__).resolve().parents[1]
def main():
    expected=set()
    for line in (ROOT/'SHA256SUMS.txt').read_text(encoding='utf8').splitlines():
        digest,name=line.split('  ',1);p=(ROOT/name).resolve()
        assert p.is_relative_to(ROOT) and p.is_file(),name
        assert hashlib.sha256(p.read_bytes()).hexdigest()==digest,name
        expected.add(name)
    actual={p.relative_to(ROOT).as_posix() for p in ROOT.rglob('*') if p.is_file() and p.name!='SHA256SUMS.txt'}
    assert expected==actual,dict(missing=sorted(expected-actual),unexpected=sorted(actual-expected))
    print(json.dumps(dict(SHA256_manifest_passed=True,files=len(expected))))
if __name__=='__main__':main()
