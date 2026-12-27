"""Record ordinary Gazebo measurements and expected motors, 200 Hz."""
from pathlib import Path
import csv,struct,gzip
out=Path('avr/traces');out.mkdir(parents=True,exist_ok=True)
keys='filtered gyro speed odom gyro_z encoder_yaw left right'.split()
for name,tag in [('cal','active'),('adaptive','float_deploy'),('lite','lite_deploy')]:
    samples={}
    for j in (0,7):
        f=Path('work/gazebo')/f'{tag}_{j:04}.trace'
        for row in csv.DictReader(f.open()):
            idx=int(row['id'])
            assert abs(float(row['sec'])-len(samples.setdefault(idx,[]))*.005)<1e-7
            samples[idx].append(struct.pack('<8f',*(float(row[k]) for k in keys)))
    assert len(samples)==14
    for idx,values in samples.items():
        if name=='cal' and len(values)<2000: continue
        path=Path('profiles/gazebo/active')/str(idx//7)
        status=int(path.with_suffix('.diag').read_text().split(',')[0])
        profile=path.with_suffix('.bin').read_bytes() if status==0 else bytes(16)
        assert len(profile)==16
        with gzip.open(out/f'{name}_{idx:03}.gz','wb') as f:
            f.write(bytes([status])+profile+b''.join(values))
# Concatenate the recorded sessions for supervised, end-to-end replay.
# At transition boundaries the supervisor cuts both outputs immediately.
for cal in sorted(out.glob('cal_*.gz')):
    idx=int(cal.stem.split('_')[-1])
    if not (Path('profiles/gazebo/lite/approved')/f'{idx//7}.bin').is_file():continue
    buf=gzip.decompress(cal.read_bytes())[:-8]+bytes(8)
    for tag in ['lite_front','lite_back']:
        data=[]
        for j in (0,7):
            f=Path('work/gazebo')/f'{tag}_{j:04}.trace'
            for row in csv.DictReader(f.open()):
                if int(row['id'])==idx:
                    assert abs(float(row['sec'])-len(data)*.005)<1e-7
                    data.append(struct.pack('<8f',*(float(row[k]) for k in keys)))
        assert len(data)==1200
        buf+=b''.join(data)[:-8]+bytes(8)
    with gzip.open(out/f'commission_{idx:03}.gz','wb') as f:f.write(buf)
