"""Timing-only replay using the same 14 Gazebo Lite trajectories and -O2 for all modes.
python matched_timing.py /path/to/active-balance /path/to/new-output-directory
Requires g++, avr-gcc 7.3, avr-libc, Node.js and avr8js 0.21.1 via NODE_PATH.
"""
import sys,os,struct,shutil,gzip,subprocess,json
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
root=Path(sys.argv[1]).resolve()
d=Path(sys.argv[2]).resolve()
d.mkdir(exist_ok=False)
for k in ['results','avr','build/avr']:(d/k).mkdir(parents=True)
shutil.copytree(root/'src',d/'src')
for k in ['probe.cpp','probe.cjs']:shutil.copy(root/'avr'/k,d/'avr'/k)
os.chdir(d/'avr')
# The original probe only benchmarks mode 3 among the floating-point modes.
# Match the published deployment harness, enabling settling in modes 1, 2 and 3.
probe=Path('probe.cpp')
assert probe.read_text().count('#if MODE==3')==1
probe.write_text(probe.read_text().replace('#if MODE==3','#if MODE==1 || MODE==2 || MODE==3'))
Path('expect.cpp').write_text(r'''
#include <cstdio>
#include "../src/Lite.h"
int main(){
    tw::Profile p;
    if(fread(&p,16,1,stdin)!=1)return 1;
#if MODE==6
    tw::Lite c;
#else
    tw::Controller<static_cast<tw::Mode>(MODE)> c;
#endif
    if(!c.begin(p))return 2;
#if MODE!=6
    c.balance.suppressChatter(true);
#endif
    float v[8];
    while(fread(v,sizeof v,1,stdin)==1){
        auto u=c.update(v[0],v[1],v[2],v[3],v[4],v[5]);
        v[6]=u.left;v[7]=u.right;fwrite(v,sizeof v,1,stdout);
    }
}
''')
def test(item):
    name,mode=item
    p='../build/avr/'+name
    subprocess.run(['g++','-std=c++17','-ffp-contract=off','-O2','-DMODE='+str(mode),'expect.cpp','-o',p],check=True)
    samples=[]
    for t in sorted((root/'avr/traces').glob('lite_*.gz')):
        raw=gzip.decompress(t.read_bytes())
        assert raw[0]==0 and len(raw)==64017
        data=raw[:17]+subprocess.run([p],input=raw[1:],capture_output=True,check=True).stdout
        assert len(data)==len(raw)
        if mode==6:assert raw==data
        dst=Path(name+t.name)
        dst.write_bytes(gzip.compress(data,compresslevel=1));samples.append(str(dst))
    assert len(samples)==14
    args='avr-g++ -O2 -Wall -Wextra -std=gnu++11 -mmcu=atmega328p -DF_CPU=16000000UL -fno-exceptions -ffunction-sections -fdata-sections -Wl,--gc-sections'.split()
    subprocess.run(args+['-DMODE='+str(mode),'probe.cpp','-o',p+'.elf'],check=True)
    with open('../results/size_'+name+'.txt','w') as out:subprocess.run(['avr-size',p+'.elf'],stdout=out,check=True)
    subprocess.run(['avr-objcopy','-O','binary','-R','.eeprom',p+'.elf',p+'.bin'],check=True)
    with open(p+'.sym','w') as out:subprocess.run(['avr-nm','-S',p+'.elf'],stdout=out,check=True)
    subprocess.run(['node','probe.cjs',name,*samples],check=True)
    r=json.loads(Path('../results/avr_'+name+'.json').read_text())
    assert r['samples']==28000 and r['maxAbsError']==0
with ThreadPoolExecutor(4) as pool:list(pool.map(test,[('fixed',1),('hybrid',2),('adaptive',3),('lite',6)]))
