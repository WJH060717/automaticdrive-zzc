"""Rebuild public result tables and the offline UI's embedded results."""
import sys
from pathlib import Path
import pandas as pd,numpy as np
folder=Path(sys.argv[1])
root=Path(__file__).resolve().parents[1]
g=pd.read_csv(folder/'groups.csv')
m=pd.read_csv(folder/'margin/groups.csv')
p=pd.concat([g,m],ignore_index=True)
p.to_csv(root/'docs/groups.csv',index=False)
r=p[(p.suite=='grid')|((p.suite=='repeat')&(p['mode']=='margin'))]
assert len(r)==420
(root/'web/results.js').write_text('const Results='+r.to_json(orient='records')+';\n')
a=pd.read_csv(folder/'trials.csv')
b=pd.read_csv(folder/'margin/trials.csv')
x=a[(a.suite=='grid')&(a['mode']=='adaptive')].sort_values(['scene','speed','lag','seed'])
y=b[(b.suite=='repeat')&(b['mode']=='adaptive')].sort_values(['scene','speed','lag','seed'])
for k in ['mae','duration','rateRms','success','accelRms','end','heading']:
    assert np.allclose(x[k].values,y[k].values,atol=1.e-9,rtol=0)
print('repeatable on 300 matched cases')
print(b.groupby(['suite','mode']).success.agg(['size','sum']))
print(b.groupby(['suite','scene','mode']).success.sum().unstack())
print(b[b.suite=='new'].groupby(['lag','mode']).success.sum().unstack())
print(b[b.suite=='new'].groupby('mode')[['mae','duration','rateRms','accelRms','p95']].mean())
q=b[b.suite=='new'].pivot(index='pair',columns='mode',values='success')
print((q.margin>q.adaptive).sum(),(q.margin<q.adaptive).sum())
print(b[b.pair.isin(q.index[q.sum(axis=1)==2])].groupby('mode')[['duration','mae','rateRms']].mean())
