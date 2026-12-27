#include "../src/Commission.h"
#include "../RobotProfile.h"
#include <cassert>
#include <iostream>
#include <fstream>
#include <random>
#include <cstring>
namespace {
tw::Release make(int dir,bool alarm=false){
    tw::Release r;
    for(int i=0;i<1200;++i)r.observe(i?0:.06f*dir,0,0,0,alarm);
    return r;
}
void qualify(){
    auto candidate=robotProfile;
    tw::Profile out=candidate;
    assert(candidate.valid());
    auto front=make(1),back=make(-1);
    tw::Qualification q(candidate);
    assert(!q.publish(out)&&!out.valid());
    assert(q.record(front,1)&&q.record(front,1)&&!q.publish(out));
    assert(q.record(back,-1)&&q.publish(out));
    assert(!memcmp(&candidate,&out,sizeof(out)));
    tw::Release shortRun;
    for(auto trial:{make(1,true),make(-1),shortRun,make(0)}){
        tw::Qualification refused(candidate);
        assert(!refused.record(trial,1));
        refused.record(front,1);refused.record(back,-1);
        assert(!refused.publish(out)&&!out.valid());
    }
    front.observe(0,0,0,0,false);
    assert(!front.passed(1));
    tw::Qualification bad(tw::Profile{});
    bad.record(make(1),1);bad.record(back,-1);
    assert(!bad.publish(out));
    tw::Calibration cal;
    assert(cal.finish(out)==tw::Calibration::Incomplete);
    for(int i=0;i<1101;++i)cal.update(0,0,0,.2f,0,0);
    assert(cal.excited==0&&cal.steering==0);
    std::cout<<"PASS qualification, invalid input, premature export, sticky failure and motion guard\n";
}
void supervisor(){
    using S=tw::Commission;
    S interrupted,wrong,broken;
    tw::Profile out;
    assert(!wrong.arm(S::Back)&&!wrong.arm(S::Fit)&&!wrong.publish(out));
    assert(interrupted.arm(S::Fit));
    interrupted.tick(0,0,0,0,0,0,false);
    assert(interrupted.stage()==S::Failed&&!interrupted.publish(out));
    assert(broken.arm(S::Fit));
    broken.tick(0,0,0,0,NAN,0,true);
    assert(broken.stage()==S::Failed&&!broken.publish(out));
    S session,badSide;
    std::ifstream in("build/session.dat",std::ios::binary);assert(in);
    tw::Profile expected;assert(in.read((char*)&expected,16));
    assert(std::memcmp(&expected,&robotProfile,16)==0);
    for(int i=0;i<4400;++i){
        if(i==0)assert(session.arm(S::Fit));
        if(i==2000){badSide=session;assert(badSide.arm(S::Front));
            badSide.tick(-.06f,0,0,0,0,0,true);assert(!badSide.publish(out)&&badSide.stage()==S::Failed);
            assert(session.arm(S::Front));}
        if(i==3200)assert(session.arm(S::Back));
        float a[8];assert(in.read((char*)a,sizeof(a)));
        assert(!session.publish(out)&&!out.valid());
        auto m=session.tick(a[0],a[1],a[2],a[3],a[4],a[5],true);
        assert(m.left==a[6]&&m.right==a[7]);
    }
    assert(session.publish(out)&&std::memcmp(&out,&expected,16)==0);
    std::cout<<"PASS supervised 4400 samples, all stage cutoffs and exact 16-byte profile\n";
}
void fixed(){
    tw::Lite a,b;
    std::mt19937 rng(90761);
    std::uniform_int_distribution<int> value(-32767,32767);
    for(auto l:{.052f,1.32f})for(auto g:{4.f,320.f})for(auto yaw:{30.f,240.f})for(auto bias:{-.2f,.2f}){
        tw::Profile p={l,g,yaw,bias};
        assert(a.begin(p)&&b.begin(p));
        for(int i=0;i<20000;++i){
            int16_t v[6];for(auto& q:v)q=value(rng);
            auto x=a.step(v[0],v[1],v[2],v[3],v[4],v[5]);
            auto y=b.update(v[0]/8192.f,v[1]/8192.f,v[2]/8192.f,v[3]/8192.f,v[4]/8192.f,v[5]/8192.f);
            assert(abs(x.left)<=8192 && abs(x.right)<=8192 && x.left+x.right==2*x.common);
            assert(x.left==y.left*8192 && x.right==y.right*8192);
        }
    }
    assert(!a.begin({0,0,100,0}));
    auto zero=a.step(10,10,10,10,10,10);
    assert(!zero.left&&!zero.right);
    std::cout<<"PASS 320000 bounded command pairs across profile corners, Q13 parity and invalid reload\n";
}
}
int main(){qualify();supervisor();fixed();}
