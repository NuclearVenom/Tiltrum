from evaluate import *
if __name__=='__main__':
    fresh=pd.read_csv(RES/'unseen_cases.csv',float_precision='round_trip')
    prev=pd.read_csv(RES/'unseen.csv')
    baseline=prev.loc[prev.controller==LEARNING].reset_index(drop=True)
    check=run(fresh,11)
    assert (check.success==baseline.success).all()
    assert np.allclose(check[METRICS],baseline[METRICS],rtol=1e-8,atol=1e-9,equal_nan=True)
    print('All original online trials reproduced')
    trials=[]
    for name,kind,secs in [('Reduce drive, online',13,10),('Reduce drive, freeze at 2.5 s',14,10),('One minute',11,60)]:
        d=run(fresh,kind,duration=secs)
        print(name,d[['success','completed','updates']].mean().to_dict(),flush=True)
        print(d.groupby(fresh.scenario).success.sum())
        d.insert(0,'controller',name)
        d.insert(0,'model','Expanded')
        trials.append(pd.concat([fresh[['id','robot','design','scenario']],d],axis=1))
    table(trials,'endurance.csv')
