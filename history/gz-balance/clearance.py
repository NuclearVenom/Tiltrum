"""Cross-check larger joint stop overshoots at finer integration. No score replacement."""
from analysis import panel, cases, write
from worlds import source,write_batch
from run import HEADER
from pathlib import Path
import concurrent.futures,subprocess,os,math
def main():
    data=panel('population')
    ids=[i for i,r in data.items() if r['gap_fraction']>1.10]
    if not ids:
        print('No peak clearance violations over 10% of half the gap.')
        return
    folder=Path('work/clearance')
    folder.mkdir(exist_ok=True,parents=True)
    keys,rows=source()
    batches=[]
    for start in range(0,len(ids),7):
        base=folder/('check%05d'%start)
        write_batch(base,[(rows[i],1,0) for i in ids[start:start+7]],keys,5)
        batches.append(base)
    def worker(j):
        env=dict(os.environ,GZ_PARTITION='gearcheck_'+str(os.getpid())+'_'+str(j),
                 ROS_DOMAIN_ID=str(21+j),ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
        todo=batches[j::4]
        if todo:subprocess.run(['build/balance','5','10','0',*map(str,todo)],check=True,env=env)
    with concurrent.futures.ThreadPoolExecutor(4) as pool:
        list(pool.map(worker,range(4)))
    Path('results/clearance.csv').write_text(HEADER+'\n'+''.join(b.with_suffix('.csv').read_text() for b in batches))
    rerun=panel('clearance')
    assert list(rerun)==ids
    def over(i,rows):
        return max(0.,rows[i]['gap_fraction']-1)*math.degrees(float(cases[i]['lash']))*.5
    print('Trials selected for clearance overshoot',len(ids))
    print('Changed pass labels',sum(data[i]['success']!=rerun[i]['success'] for i in ids))
    print('Peak overrun in degrees at 2.5 and 1 ms',max(over(i,data) for i in ids),max(over(i,rerun) for i in ids))
    print('Number above 10 percent after rerun',sum(rerun[i]['gap_fraction']>1.1 for i in ids))
if __name__=='__main__':main()
