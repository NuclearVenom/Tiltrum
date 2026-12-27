"""Portable, checksummed source and data package. No simulator build directories."""
from pathlib import Path
import tarfile,hashlib,io,zipfile,sys
def digest(v):return hashlib.sha256(v).hexdigest()
def zip_lib():
    out=Path('../Tiltrum-0.6.0.zip')
    with zipfile.ZipFile(out,'w',zipfile.ZIP_DEFLATED) as z:
        for p in sorted(Path('Tiltrum').rglob('*')):
            if p.is_file():
                if p.parent.name=='src' and p.name!='Tiltrum.h':assert p.read_bytes()==Path('src',p.name).read_bytes()
                z.write(p)
    with zipfile.ZipFile(out) as z:assert z.testzip() is None
    print(out,out.stat().st_size,flush=True)
def make():
    files=[]
    for p in sorted(Path('.').rglob('*')):
        if str(p) in ['assess.py','gzfinish.sh','gzmove.sh','gzstart.sh','move.sh','package.py','report.py','stress.sh','stress_summary.py','traces.sh']:continue
        if p.is_dir() or p.suffix in ('.pyc','.log','.pdf','.html') or p.name.endswith('_pose.csv'):continue
        if p.parts[0] not in ['src','fast','gazebo','avr','tests','Tiltrum','results'] and len(p.parts)>1:continue
        if p.parts[0]=='tests' and 'replays' in p.parts:continue
        if p.name=='SHA256SUMS' or p.name=='dev_motion.csv':continue
        files.append(p)
    s=Path('SHA256SUMS')
    s.write_text(''.join(digest(p.read_bytes())+'  '+str(p)+'\n' for p in files))
    files.append(s)
    out=Path('../mobility-study.tar.xz')
    with tarfile.open(out,'w:xz',preset=6) as tar:
        for p in files:tar.add(p,arcname='mobility-study/'+str(p),recursive=False)
    with tarfile.open(out,'r|xz') as tar:
        for f in tar:
            path=Path(*Path(f.name).parts[1:])
            assert tar.extractfile(f).read()==path.read_bytes()
    print(out,out.stat().st_size,'bytes',len(files),'files')
zip_lib()
if '--library' not in sys.argv:make()
