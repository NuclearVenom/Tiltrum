"""Verify input generation, pairing, profile identity and controller/runner hashes."""
from pathlib import Path
from hashlib import sha256
import csv,struct,tarfile,subprocess,sys
def digest(path):return sha256(Path(path).read_bytes()).hexdigest()
def manifest(name):
    return {s.split()[1]:s.split()[0] for s in Path('results',name+'.sha256').read_text().splitlines()}
def read(p):
    with open(p) as f:return list(csv.DictReader(f))
for k in ['panels','frozen']:subprocess.run(['sha256sum','-c','--quiet','results/'+k+'.sha256'],check=True)
for f in Path('src').glob('*'):
    if f.name=='Host.h': continue
    assert digest(f)==digest('Tiltrum/src/'+f.name)
for group in sys.argv[1:] or ['test','gztest']:
    b=read('inputs/'+group+'_motion.csv')
    q=read('results/'+group+'_single_qualification.csv')
    ok={int(r['design']) for r in q if int(r['approved'])}
    with tarfile.open(group+'_profiles.tar.gz') as profile:
        prefix='profiles/'+group+'/single/approved/'
        ids={int(Path(t).stem) for t in profile.getnames() if t.startswith(prefix) and t.endswith('.bin')}
        assert ids==ok
        for i in ok:
            data=profile.extractfile(prefix+str(i)+'.bin').read()
            assert len(data)==4 and .052<=struct.unpack('<f',data)[0]<=1.32
    for phase in ['motion','stress']:
        tag=phase+('-fast' if group=='test' else '')
        x,y=manifest('old-'+tag),manifest('new-'+tag)
        assert x.pop('src/Motion.h')==digest('Original.h')
        assert y.pop('src/Motion.h')==digest('src/Motion.h')
        assert x==y
        pre='' if phase=='motion' else 'build/stress/'
        assert all(digest(pre+f)==h for f,h in x.items())
    probes=read('results/'+group+'_edges.csv')
    assert all(abs(float(x['map_error_m']))<=.04 and .46<=float(x['varied_front_m'])<=.635 for x in probes)
    assert [x['id'] for x in probes]==[r['id'] for r in b if int(r['id'])%12==11]
    for i in range(0,len(b),60):
        r=b[i:i+60]
        for j in range(12):
            assert len({(k['seed'],k['tilt'],k['grip'],k['voltage'],k['gap_init']) for k in r[j::12]})==1
            assert r[36+j]['payload']==r[48+j]['payload'] and r[36+j]['pd']==r[48+j]['pd']
            assert r[12+j]['payload']==r[24+j]['payload']
    if group=='gztest':
        for item,actual in manifest('gzedges').items():
            src={'gztest_edges.csv':'results/gztest_edges.csv','gazebo/controller.cpp':'build/edges/controller.cpp','worlds.py':'build/edges/worlds.py'}.get(item,item)
            assert digest(src)==actual
        without=Path('src/Motion.h').read_text().replace('help+=correction;', 'help+=0.f; // Disable only the extra tilt term.')
        for item,actual in manifest('without').items():
            assert actual==(sha256(without.encode()).hexdigest() if item=='src/Motion.h' else digest(item))
    print(group,len(ok),'approved profiles. Runner, input, loading and pairing checks passed.')
