"""Compact, lossless MCU inputs, outputs and expected profile for each reflash."""
from pathlib import Path
import csv,struct,gzip,sys
out=Path('avr/traces');out.mkdir(parents=True,exist_ok=True)
keys='filtered gyro speed odom gyro_z encoder_yaw left right'.split()
for name in sys.argv[1:]:
    cal=name=='cal'
    samples={}
    sources=range(3 if cal else 2)
    for j in sources:
        f=Path('work/gz')/f'{name}_{7*j:04}.trace'
        for row in csv.DictReader(f.open()):
            id=int(row['id'])
            if cal and id//7 not in (0,1,17,19):continue
            assert abs(float(row['sec'])-len(samples.setdefault(id,[]))*.005)<1e-7
            samples[id].append(struct.pack('<8f',*(float(row[k]) for k in keys)))
    assert len(samples)==(4 if cal else 14)
    for id,values in samples.items():
        path=Path('profiles/gazebo')/str(id//7)
        status=int(path.with_suffix('.diag').read_text().split(',')[0])
        profile=path.with_suffix('.bin').read_bytes() if status==0 else bytes(16)
        assert len(profile)==16
        with gzip.open(out/f'{name}_{id:03}.gz','wb') as f:
            f.write(bytes([status])+profile+b''.join(values))
    print(name,len(samples),sum(map(len,samples.values())),flush=True)
