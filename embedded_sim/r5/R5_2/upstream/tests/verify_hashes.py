from pathlib import Path
import hashlib,json
ROOT=Path(__file__).resolve().parents[1]
def main():
    count=0
    for line in (ROOT/'SHA256SUMS.txt').read_text(encoding='utf8').splitlines():
        digest,name=line.split('  ',1);p=(ROOT/name).resolve();assert p.is_relative_to(ROOT)
        assert hashlib.sha256(p.read_bytes()).hexdigest()==digest,name;count+=1
    print('SHA256SUMS_PASS',count,'files')
    return count
if __name__=='__main__':main()
