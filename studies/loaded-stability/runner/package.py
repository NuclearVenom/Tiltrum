"""Assemble a reproducible study plus an installable Uno library and verify both."""
from pathlib import Path
import hashlib,subprocess,zipfile
from sys import argv
def digest(b):return hashlib.sha256(b).hexdigest()
def bundle(dest,prefix,items):
    checks=[]
    with zipfile.ZipFile(dest,'w',compression=zipfile.ZIP_DEFLATED,compresslevel=6) as out:
        for name,p in sorted(items.items()):
            out.write(p,prefix+'/'+name)
            checks.append(digest(p.read_bytes())+'  '+name+'\n')
        if prefix=="loaded-stability":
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
bundle(Path('../Tiltrum-0.4.0.zip'),'Tiltrum',{str(f.relative_to(lib)):f for f in lib.rglob('*') if f.is_file()})
if '--library' in argv:raise SystemExit
for key in ['frozen','inputs']:
    subprocess.run(['sha256sum','-c','--quiet','results/'+key+'.sha256'],check=True)
for f in ('loaded.pdf','loaded.html','README.md','results/gztest_decisions.csv','results/outcomes.csv'):
    assert Path(f).stat().st_size
items={str(p):p for p in Path('.').rglob('*') if p.is_file() and not set(p.parts).intersection({'build','__pycache__','.git','SHA256SUMS'}) and p.suffix!='.pyc'}
bundle(Path('../loaded-stability-study.zip'),'loaded-stability',items)
