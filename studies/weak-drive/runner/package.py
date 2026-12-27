"""Assemble a reproducible study plus an installable Uno library and verify both."""
from pathlib import Path
from analyze import read,R,audit
import hashlib,subprocess,zipfile
from sys import argv
def digest(b):return hashlib.sha256(b).hexdigest()
def bundle(dest,prefix,items):
    checks=[]
    with zipfile.ZipFile(dest,'w',compression=zipfile.ZIP_DEFLATED,compresslevel=6) as out:
        for name,p in sorted(items.items()):
            out.write(p,prefix+'/'+name)
            checks.append(digest(p.read_bytes())+'  '+name+'\n')
        if prefix=='safety':
            out.writestr(prefix+'/SHA256SUMS',''.join(checks))
    with zipfile.ZipFile(dest) as z:
        assert z.testzip() is None
        for row in checks:
            sha,p=row.rstrip().split('  ',1)
            assert digest(z.read(prefix+'/'+p))==sha
        print(dest,dest.stat().st_size,'bytes',len(z.namelist()),'files')
lib=Path('Tiltrum')
for f in (lib/'src').glob('*'):
    if f.name!='Tiltrum.h':assert f.read_bytes()==(Path('src')/f.name).read_bytes()
bundle(Path('../Tiltrum-0.2.0.zip'),'Tiltrum',{str(f.relative_to(lib)):f for f in lib.rglob('*') if f.is_file()})
if '--library' in argv:raise SystemExit
for key in ['frozen','inputs']:
    subprocess.run(['sha256sum','-c',f'results/{key}.sha256'],stdout=subprocess.DEVNULL,check=True)
assert len(read(R/'summary.csv'))==21
assert len(read(R/'hardware.csv'))==5
for method,expected in [('legacy',2),('single',8),('four',4)]:
    rows=read(R/('repeat_'+method+'.csv'));assert len(rows)==29
    audit(rows,10)
    assert sum(1-int(x['completed']) for x in rows[1:])==expected
    match=next(x for x in read(R/('gzweak_'+method+'_fit.csv')) if x['id']=='77')
    for k in ('completed','seconds','peak_deg','max_x','success'):
        assert rows[0][k]==match[k],(method,k,rows[0][k],match[k])
assert all(k in (R/'serial.txt').read_text() for k in ['reject passed','timeout passed','approve passed'])
for g in ('reduced','fresh','weak'):
    assert 'verified' in (R/(g+'_checks.txt')).read_text()
for p in ('safety.html','safety.pdf','README.md','PLAN.md'):
    assert Path(p).is_file()
selected={}
for p in Path('.').rglob('*'):
    if (p.is_file() and p.suffix!='.pyc' and p.parts[0] not in ('__pycache__','build','SHA256SUMS','work','profiles')):
        selected[str(p)]=p
bundle(Path('../weak-drive-study.zip'),'safety',selected)
