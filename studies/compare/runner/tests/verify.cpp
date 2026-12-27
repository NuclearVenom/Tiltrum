#define VERIFY
#include "../avr/traces.cpp"
#include <cassert>
template<class T> void faults(){
    T c; assert(!c.running());
    assert(!c.arm(T::Front));assert(c.stage()==T::Failed);
    assert(!c.arm(T::Fit));
    T t;assert(t.arm(T::Fit));
    auto u=t.tick(0,0,0,0,0,0,false);
    assert(t.stage()==T::Failed && !u.left && !u.right);
    T b;assert(b.arm(T::Fit));
    auto v=b.tick(NAN,0,0,0,0,0,true);
    assert(b.stage()==T::Failed && !v.left && !v.right);
    T a;assert(a.arm(T::Fit));a.abort();assert(!a.running());
    assert(!a.arm(T::Fit));
}
int main(int argc,char**argv){
    if(argc!=2)return 2;
    string folder=argv[1];
    faults<tw::SingleCommission>();faults<tw::Commission>();
    for(float bad : {NAN,INFINITY,0.f,-.3f,.05f,1.4f}){
        tw::SingleDrive d;assert(d.begin({.27f}));assert(!d.begin({bad}));
        auto m=d.update(.1f,.3f,0,0,0,0);assert(!m.left&&!m.right);
    }
    tw::Length trial{.12f};tw::SingleCommission s;assert(!s.publish(trial));assert(!trial.valid());
    auto a=load("inputs/reduced_cal.csv"),b=load("inputs/reduced_front.csv"),c=load("inputs/reduced_back.csv");
    int n1=0,n4=0;
    for(unsigned i=0;i<a.size();i++){
        Input steps[]={a[i],b[i],c[i]};
        tw::Length one={};tw::Profile four={};Stream f1,f4,c1,c4;
        bool ok1=commission<tw::SingleCommission,tw::Length,tw::SingleFit>(steps,one,f1,c1);
        bool ok4=commission<tw::Commission,tw::Profile,tw::Calibration>(steps,four,f4,c4);
        string p=folder+"/single/approved/"+to_string(i),q=folder+"/four/approved/"+to_string(i);
        assert(fs::exists(p+".bin")==ok1 && fs::exists(q+".bin")==ok4);
        if(ok1){++n1;assert(one.metres==host::one(p).metres);}
        if(ok4){++n4;auto value=host::read(q);assert(!memcmp(&value,&four,16));}
    }
    cout<<"Matched staged qualifications and profile bytes on "<<a.size()<<" designs. Single "<<n1<<", four "<<n4<<". Invalid profile, disarm and fault tests passed.\n";
}
