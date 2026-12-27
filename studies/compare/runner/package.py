"""Validate source and data and build the uploadable library and full study archive."""
import zipfile,hashlib,csv,json,subprocess,sys
from pathlib import Path
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def archive(dest,prefix,items):
    with zipfile.ZipFile(dest,'w',compression=zipfile.ZIP_DEFLATED,compresslevel=6) as out:
        for name,p in sorted(items.items()):out.write(p,prefix+'/'+name)
        if prefix=='compare':
            out.writestr(prefix+'/SHA256SUMS',''.join(sha(p)+'  '+k+'\n' for k,p in sorted(items.items())))
    with zipfile.ZipFile(dest) as check:
        assert check.testzip() is None
        print(dest,len(check.namelist()),dest.stat().st_size)
lib=Path('Tiltrum')
for f in (lib/'src').glob('*'):
    if f.name!='Tiltrum.h':assert f.read_bytes()==(Path('src')/f.name).read_bytes()
archive(Path('Tiltrum-0.1.0.zip'),'Tiltrum',{str(f.relative_to(lib)):f for f in lib.rglob('*') if f.is_file()})
if '--library' in sys.argv:sys.exit(0)
for key in ['frozen','inputs']:
    subprocess.run(['sha256sum','-c',f'results/{key}.sha256'],stdout=subprocess.DEVNULL,check=True)
assert Path('comparison.pdf').exists() and Path('comparison.html').exists()
combined=[]
for panel in ['reduced','gazebo']:
    with open(f'results/{panel}_summary.csv') as f:rows=list(csv.DictReader(f))
    assert len(rows)==5
    combined+=rows
    for m in rows:
        assert int(m['passes'])<=int(m['tested'])<=int(m['scheduled'])
        assert int(m['tested'])==7*int(m['eligible'])
        assert round(100*int(m['passes'])/int(m['scheduled']),5)==float(m['scheduled_pct'])
        assert int(m['joint_pass'])<=int(m['passes'])
        assert int(m['common_pass'])<=int(m['passes'])
    assert Path(panel+'_profiles.tar.gz').exists()
with open('results/comparison.csv','w') as f:
    w=csv.DictWriter(f,combined[0].keys(),lineterminator='\n');w.writeheader();w.writerows(combined)
archive(Path('../two-wheel-comparison.zip'),'compare',{str(p):p for p in Path('.').rglob('*') if p.is_file() and p.parts[0] not in ['build','__pycache__','work','profiles','SHA256SUMS'] and p.suffix not in ('.pyc','.zip')})
