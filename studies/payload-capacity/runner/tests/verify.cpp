#define TUNING
#include "../fast/main.cpp"
#include "../src/Capacity.h"
#include <cassert>
#include <map>
#include <set>
using namespace std;
using namespace tw;
struct Frame{float s[8];};
template<class Handler> bool simulate(const Input& a,int n,vector<Frame>& frames,Handler tick){
    Physics sim(a.p);double buf[16][2]={};int d=int(a.p[delay]);
    for(int i=0;i<n;i++){
        Frame f={};float* s=f.s;sim.read(i,s);
        auto m=tick(s);s[6]=m.left;s[7]=m.right;frames.push_back(f);
        buf[i%16][0]=m.left;buf[i%16][1]=m.right;
        for(int j=0;j<5;j++)sim.step(buf[(i+16-d)%16],(i*5+j+.00001)*sim.h);
        if(fabs(sim.error((i+1)*dt))>35*deg || hypot(sim.x,sim.y)>3)return false;
    }
    return true;
}
void check(){
    Length p{.3f};LoadLimits c{60,20};
    assert(c.valid() && c.grams(Cargo::Centered,1001)==600 && c.grams(Cargo::Shifting,2000)==400);
    assert(c.allows(Cargo::Centered,2000,1200,true)&&!c.allows(Cargo::Centered,2000,1201,true));
    assert(!c.allows(Cargo::Centered,0,20,true)&&!c.allows(Cargo::Centered,2000,1,false));
    assert(!c.allows(Cargo::Unknown,2000,1,true)&&!c.allows(Cargo::Centered,2000,0,true));
    assert(!c.allows(Cargo::Centered,UINT32_MAX,1,true)&&!c.allows(Cargo::Centered,1500,UINT32_MAX,true));
    for(auto bad:{LoadLimits{90,20},LoadLimits{20,40},LoadLimits{35,0}})assert(!bad.allows(Cargo::Centered,2000,1,true));
    for(int i=0;i<9;++i){
        CapacityCheck h;
        assert(h.begin(p));assert(h.arm(h.Front));
        float s[6]={.060f};
        if(i<6)s[i]=i%2?NAN:INFINITY;
        if(i==6)s[0]=-.060f;if(i==7)s[3]=.5f;
        auto m=h.tick(s[0],s[1],s[2],s[3],s[4],s[5],i!=8);
        Length x=p;LoadLimits y=c;
        assert(!m.left&&!m.right&&!h.publish(x,y)&&h.stage()==h.Failed);
        assert(!x.valid()&&!y.centered&&!y.shifting&&!h.arm(h.Front));
    }
    CapacityCheck a,b;assert(!a.begin({NAN})&&!b.arm(b.Back));
    cout<<"Sensor, bounds, wrong direction, timing, stage order and mass gate checks passed.\n";
}
int main(){
    check();
    auto a=load("inputs/test_cal.csv"),b=load("inputs/test_front.csv"),c=load("inputs/test_back.csv");
    ifstream claims("results/test_capacity.csv");string l;getline(claims,l);
    map<int,pair<int,int>> policy;
    while(getline(claims,l)){
        replace(l.begin(),l.end(),',',' ');istringstream row(l);
        int n,x,y;row>>n>>x>>y;policy[n]={x,y};
    }
    int ok=0;
    set<pair<int,int>> chosen;
    for(unsigned i=0;i<a.size();++i){
        vector<Frame> v;
        SingleFit fit;Length p{};
        bool done=simulate(a[i],2000,v,[&](float*s){return fit.update(s[0],s[1],s[2],s[3],s[4],s[5]);});
        v.clear(); CapacityCheck h;
        bool valid=done && fit.finish(p)==SingleFit::Ready && h.begin(p);
        for(int j=0;j<2&&valid;++j){
            valid=h.arm(j?h.Back:h.Front)&&simulate(j?c[i]:b[i],1200,v,[&](float*s){
                return h.tick(s[0],s[1],s[2],s[3],s[4],s[5],true);
            })&&h.stage()!=h.Failed;
        }
        LoadLimits caps{};Length value{};
        valid=valid&&h.publish(value,caps);
        assert(valid==bool(policy.count(i)));
        if(!valid)continue;
        ++ok;assert(value.metres==p.metres && policy[i]==make_pair(int(caps.centered),int(caps.shifting)));
        if(chosen.size()<6&&chosen.insert(policy[i]).second){
            ofstream f("build/cap_"+to_string(chosen.size())+".raw",ios::binary);
            uint8_t bytes[17]={};memcpy(bytes+1,&value,4);memcpy(bytes+5,&caps,2);
            f.write((char*)bytes,sizeof bytes);f.write((char*)v.data(),v.size()*sizeof(Frame));
            cout<<"Replay "<<chosen.size()<<" design "<<i<<" limits "<<int(caps.centered)<<","<<int(caps.shifting)<<"\n";
        }
    }
    assert(ok>0&&chosen.size()==6);
    cout<<"Verified "<<a.size()<<" end-to-end decisions and "<<ok<<" published limits.\n";
}
