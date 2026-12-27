"""Final comparison with locked settings. Run from this directory with Python 3.12."""
from cases import *
PREVIOUS='Previous guard'
LEARNING='Online ID'
STATIC='ID frozen'
RADIUS='Radius schedule'
OLD_RLS='Observer + RLS'
policies={LEARNING:11,STATIC:12,PREVIOUS:8,RADIUS:7,OLD_RLS:5}
def gains(key):
    return json.load(open('gains.json'))[OLD_RLS] if key==OLD_RLS else np.zeros(14)
def report(p,method,model='Expanded',sub=5):
    d=run(p,policies[method],gains(method),sub=sub)
    print(model,method,len(p),'passed',int(d.success.sum()),round(d.success.mean()*100,2),
          'finished',int(d.completed.sum()),flush=True)
    d.insert(0,'controller',method);d.insert(0,'model',model)
    return pd.concat([p[['id','robot','design','scenario']],d],axis=1)

def table(data,filename):
    d=pd.concat(data,ignore_index=True)
    d.to_csv(RES/filename,index=False,float_format='%.10g')
    return d

def previous():
    # Original draws with extra physics disabled.
    old=pd.read_csv('legacy.csv',float_precision='round_trip').rename(columns={'rep':'design'})
    old['robot']=old.robot.replace({'New designs':'New'})
    old['id']=old.id.astype(int)
    return plain(old)

def freeze():
    fresh=sample(78294451,512)
    familiar=sample(5120662,512,'known')
    reference=sample(1989464,64,'reference')
    for name,p in [('unseen',fresh),('familiar',familiar),('reference',reference)]:
        p.to_csv(RES/(name+'_cases.csv'),index=False)
    return fresh,familiar,reference

def main():
    fresh,known,ref=freeze()
    print('Independent new designs')
    detailed=table([report(fresh,key) for key in policies],'unseen.csv')
    print('Fine time step')
    table([report(fresh,key,sub=10) for key in [LEARNING,STATIC,PREVIOUS]],'fine.csv')
    print('Eight original chassis with fresh draws')
    table([report(known,key) for key in [LEARNING,PREVIOUS,RADIUS]],'familiar.csv')
    print('Reference chassis based on catalog data')
    table([report(ref,key) for key in [LEARNING,PREVIOUS]],'reference.csv')
    print('Legacy cases and physics')
    old=previous()
    table([report(old,key,'Original') for key in [LEARNING,PREVIOUS]],'legacy.csv')
    print('One-factor changes in physical model')
    changes=[]
    for field in ['lash','incline','grip','rolling','torque','delay']:
        trial=fresh.copy()
        if field=='torque':trial.torque*=1.30
        elif field=='grip':trial.grip=1.;trial.patch=1.
        else:trial[field]=0.
        changes.append(report(trial,LEARNING,field))
    table(changes,'sensitivity.csv')
    print('Complete')
if __name__=='__main__': main()
