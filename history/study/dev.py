from cases import *
dev=sample(144,48)
start=np.array([4.,5.,.225,.080,.85,.035,.205,.09,0,0,0,0,0,0])
def stats(p,d):
    print('pass, stay, penalties',d[['success','completed','loss','sat_s','slip_s','max_x','updates']].mean().round(3).to_dict())
    print(d.groupby(p.scenario)[['success','completed','tail_v','tail_x','tail_deg','sat_s']].mean().round(3))
    print('ID correlation', d[['L','L_reference','B','B_reference']].corr().round(2))
    print('error',np.quantile((d['L']/d.L_reference),[.1,.5,.90]),np.quantile(d.B/d.B_reference,[.1,.5,.9]))
if __name__=='__main__':
    d=run(dev,9,start);stats(dev,d)
    print(pd.concat([dev[['height','radius','torque','lag','delay','tilt']],d[['B','B_reference','L','L_reference','updates','tail_v','tail_x','success']]],axis=1).head(20).round(3).to_string())
