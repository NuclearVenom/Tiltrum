// Sequential replay of the same observer that runs on the Uno. Read no target
// geometry or outcome. Echo and compare every valid in-stage command.
#define EMBED_EXTRACT
#include "extract.cpp"
#include "src/Loaded.h"
#include <cassert>
#include <set>
using L=LoadedCheck;
void tests(){
    L p;Length a{.20f};LoadLimits caps{60,20};
    auto start=[&](L& k){return k.begin(a,caps,Cargo::Centered,2000,1000,60,true);};
    assert(!p.begin(a,caps,Cargo::Unknown,2000,1000,60,true));
    assert(!start(p));
    L y;assert(!y.begin(a,caps,Cargo::Centered,2000,1201,60,true));
    L z;assert(!z.begin(a,caps,Cargo::Shifting,2000,400,60,false));
    L b;assert(!b.begin(a,caps,Cargo::Shifting,2000,80,60,true));
    L c;assert(start(c));assert(!c.arm(L::LoadedFront,true));
    L d;assert(start(d)&&!d.arm(L::EmptyFront,false));
    Center out;
    for(int i=0;i<12;i++){
        L k;assert(start(k)&&k.arm(L::EmptyFront,true));
        float s[6]={.061f};
        if(i<6)s[i]=i&1?NAN:INFINITY;
        if(i==6)s[0]=-.061f;
        if(i==7)s[3]=.4f;
        if(i==8)s[1]=5;
        if(i==9)s[2]=1.8f;
        if(i==10)s[0]=.22f;
        auto m=k.tick(s[0],s[1],s[2],s[3],s[4],s[5],i!=11);
        assert(!m.left&&!m.right&&k.stage()==L::Failed&&!k.finish(out,true,true)&&!out.valid());
    }
    cerr<<"Fault tests passed.\n";
}
#pragma pack(push,1)
struct Input {Length length;LoadLimits caps;Cargo kind;uint16_t emptyG,loadG,radius;uint8_t verified;};
#pragma pack(pop)
static_assert(sizeof(Input)==14);
const char* labels[]={"none","order","conditions","profile","mass","sensor","release","limit","baseline","settling","repeat","range","lever","offset","cancelled"};
int main(int argc,char**argv){
    tests();
    string g=argv[1],root="build/cache/profiles/"+g+"/single/";
    ifstream caps("results/"+g+"_capacity.csv");string line;getline(caps,line);
    map<int,LoadLimits> limits;
    while(getline(caps,line)){auto f=fields(line);limits[stoi(f[0])]={uint8_t(stoi(f[1])),uint8_t(stoi(f[2]))};}
    ifstream input("inputs/"+g+"_plus.csv");getline(input,line);
    ofstream out("results/"+g+"_decisions.csv");
    out<<"design,slot,emptyG,loadG,radiusMM,prior,proof,estimated,forward,up,body,allow,why,phase,nplus,nminus,checks\n"<<setprecision(9);
    int seen=0,yes=0,replayed=0;set<int> probes;
    while(getline(input,line)){
        auto f=fields(line);
        int i=stoi(f[2]),j=stoi(f[0])%32;
        if(!limits.count(i))continue;
        Input r{host::one(root+"approved/"+to_string(i)),limits.at(i),j<2?Cargo::Centered:Cargo::Shifting,
            uint16_t(floor(1000*(stod(f[4])+stod(f[8])))),uint16_t(ceil(1000*stod(f[12]))),
            uint16_t(lround(1000*stod(f[7]))),1};
        L session;
        bool prior=session.begin(r.length,r.caps,r.kind,r.emptyG,r.loadG,r.radius,r.verified);
        assert(prior==r.caps.allows(r.kind,r.emptyG,r.loadG,true));
        int phase=-1,n[4]={},checks=0;
        vector<Record> frames;
        for(int k=0;prior&&k<4;++k){
            phase=k;
            string dir=vector<string>{"front","back","plus","minus"}[k];
            int key=32*i+(k<2?0:j+(k==3?4:0));
            auto trace=load(root+dir+"/"+to_string(i)+"_"+to_string(key)+".raw");
            assert(session.arm(L::Stage(2+2*k),true));
            const int end=k<2?1200:2000;
            for(auto v:trace){
                auto m=session.tick(v.t,v.w,v.v,v.x,v.z,v.yaw,true);
                ++n[k];
                if(session.running()){
                    if(m.left!=v.l||m.right!=v.r)throw runtime_error("motor discrepancy");
                    ++checks;
                }else assert(!m.left&&!m.right);
                v.l=m.left;v.r=m.right;
                frames.push_back(v);
                if(!session.running())break;
            }
            if(session.running())session.abort(); // harness stop before full trace
            if(session.stage()==L::Failed)break;
            assert(n[k]==end);
        }
        Center c;
        bool proof=session.stage()==L::Disarm;
        bool allowed=false;
        if(proof){
            auto copy=session;
            Center tmp;
            assert(!copy.finish(tmp,false,true)&&!tmp.valid());
            copy=session;assert(!copy.finish(tmp,true,false)&&!tmp.valid());
            allowed=session.finish(c,true,true);
            assert(allowed==(session.stage()==L::Passed));
            assert(!allowed||c.valid());
            int which=j+(allowed?0:4);
            if(g=="test"&&c.valid()&&!probes.count(which)&&which<6){
                ofstream raw("build/replay"+to_string(which)+".raw",ios::binary);
                raw.write((char*)&r,sizeof r);
                raw.write((char*)frames.data(),frames.size()*sizeof(Record));
                uint8_t a=allowed,b=session.failure(),d=session.stage();
                raw.write((char*)&a,1);raw.write((char*)&c,sizeof c);raw.write((char*)&b,1);raw.write((char*)&d,1);
                assert(raw&&frames.size()==6400&&sizeof c==12);
                probes.insert(which);
            }
        }
        out<<i<<","<<j<<","<<r.emptyG<<","<<r.loadG<<","<<r.radius<<","<<prior<<","<<proof<<","<<c.valid()<<","<<c.forward<<","<<c.up<<","<<c.body<<","<<allowed<<","<<labels[session.failure()]<<","<<phase<<","<<n[2]<<","<<n[3]<<","<<checks<<"\n";
        ++seen;yes+=allowed;replayed+=checks;
    }
    if(!seen||seen!=int(4*limits.size()))return 2;
    cerr<<g<<" proposals "<<seen<<" allowed "<<yes<<" matching commands "<<replayed<<" traces "<<probes.size()<<"\n";
}
