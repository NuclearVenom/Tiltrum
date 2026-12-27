"""Export the pre-control measurements and actual motion every 5 ms for one trial."""
from final_test import *
if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument("id",type=int,help="id from results/final/test_cases.csv")
    ap.add_argument("--method",choices=CONTROLLERS,default=LAST)
    args=ap.parse_args()
    f=pd.read_csv(FINAL/'test_cases.csv',float_precision='round_trip')
    if not args.id in f.id.values: ap.error("Invalid trial ID")
    tr=replay(f,args.id,args.method)
    filename=FINAL/f"trial_{args.id}_{args.method.replace(' ','_')}.csv"
    tr.to_csv(filename,index=False)
    print(f.loc[f.id==args.id].T.to_string(header=False))
    print(f"{len(tr)} samples saved in {filename}")
