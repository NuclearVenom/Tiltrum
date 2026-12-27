#define VERIFY
#include "../avr/traces.cpp"
#include <cassert>
using Session=tw::SingleCommission;
void interlock(){
    tw::SingleFit a;
    a.update(0,0,0,.12f,0,0);
    assert(!a.rescueTick);
    a.robot.balance.initialize({.20f,tw::fitDrive,62,0});
    a.update(0,0,0,.13f,0,0);assert(!a.rescueTick);
    a.robot.balance.initialize({.4f,tw::fitDrive,62,0});
    a.update(0,0,0,-.13f,0,0);
    assert(a.rescueTick==3&&!a.probing&&a.robot.balance.estimatedResponse()==tw::rescueDrive);
    for(int i=0;i<1100;i++)a.update(0,0,0,0,0,0);
    assert(a.rescueTick==3 && a.excited==0 && a.steering==0);
    for(int i=0;i<17;i++){
        float v[6]={};
        if(i<6)v[i]=NAN;
        else if(i<12)v[i-6]=INFINITY;
        else if(i<14)v[0]=i==12?.19f:-.19f;
        else if(i<16)v[3]=i==14?.45f:-.45f;
        Session s;assert(s.arm(Session::Fit));assert(!s.recoveryActive());
        s.tick(0,0,0,.13f,0,0,true);
        assert(s.recoveryActive());
        auto m=s.tick(v[0],v[1],v[2],v[3],v[4],v[5],i!=16);
        assert(!m.left&&!m.right&&s.stage()==Session::Failed&&!s.running()&&!s.recoveryActive());
        tw::Length bad{.20f};
        assert(!s.publish(bad)&&!bad.valid()&&!s.arm(Session::Fit));
        auto n=s.tick(.1f,0,0,0,0,0,true);assert(!n.left&&!n.right);
    }
    tw::SingleFit b;
    auto x=b.update(0,0,0,.45f,0,0);
    auto y=b.update(.1f,0,0,0,0,0);
    tw::Length invalid{.30f};
    assert(!x.left&&!x.right&&!y.left&&!y.right&&b.finish(invalid)==b.Unsafe&&!invalid.valid());
    tw::SingleDrive d;assert(!d.begin({NAN}));auto z=d.update(.1f,0,0,0,0,0);
    assert(!z.left&&!z.right);
    cout<<"Threshold, probe, interlock, invalid profile and fault tests passed.\n";
}
int main(int argc,char**argv){
    interlock();
    if(argc==1)return 0;
    if(argc!=3)return 2;
    string panel=argv[1],folder=argv[2];
    auto a=load("inputs/"+panel+"_cal.csv"),b=load("inputs/"+panel+"_front.csv"),c=load("inputs/"+panel+"_back.csv");
    int approved=0;
    for(size_t i=0;i<a.size();i++){
        Input steps[]={a[i],b[i],c[i]};
        tw::Length one={};Stream f,capture;
        bool valid=commission<Session,tw::Length,tw::SingleFit>(steps,one,f,capture);
        string p=folder+"/single/approved/"+to_string(i);
        assert(fs::exists(p+".bin")==valid);
        if(valid){++approved;assert(one.metres==host::one(p).metres);}
    }
    cout<<panel<<" verified "<<a.size()<<" guarded decisions and "<<approved<<" exact four-byte exports.\n";
}
