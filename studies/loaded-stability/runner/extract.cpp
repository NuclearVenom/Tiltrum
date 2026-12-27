#include "src/Measure.h"
#include "src/Host.h"
#include <iostream>
#include <sstream>
#include <algorithm>
#include <vector>
#include <map>
using namespace tw;
struct Record{float t,w,v,x,z,yaw,l,r;};
struct Status{
    Window w[2];
    bool full=true;
    uint16_t stop[2]={},ticks[2]={};
    int alarms[2]={};float minimum=1;
};
using namespace std;
vector<Record> load(string name){
    ifstream f(name,ios::binary|ios::ate);
    if(!f||f.tellg()%sizeof(Record))throw runtime_error(name);
    vector<Record> a(f.tellg()/sizeof(Record));
    f.seekg(0);f.read((char*)a.data(),sizeof(Record)*a.size());if(!f||a.size()>2000)throw runtime_error(name);
    return a;
}
Motion readPair(const string& root,int id,int j,Status& s,Length l){
    Motion a;
    for(int d=0;d<2;++d){
        string folder=j<0?(d?"back":"front"):(d?"minus":"plus");
        int k=32*id+(j<0?0:4*d+j);
        auto data=load(root+folder+"/"+to_string(id)+"_"+to_string(k)+".raw");
        auto &w=s.w[d];uint16_t end=j<0?1200:2000;s.full&=data.size()==end;
        SingleDrive drive;drive.begin(l);
        for(auto v:data){
            int i=s.ticks[d]++;
            auto m=drive.update(v.t,v.w,v.v,v.x,v.z,v.yaw);
            if(v.l!=m.left || v.r!=m.right)throw runtime_error("feedback disagreement");
            if(!s.stop[d]&&!(fabs(v.t)<.215f&&fabs(v.w)<5&&fabs(v.x)<.40f&&fabs(v.v)<1.8f))s.stop[d]=i+1;
            w.sample(a,d?-1:1,i,v.t,v.w,v.v,v.x,m.common,end);
            s.alarms[d]+=drive.warning();
            s.minimum=min(s.minimum,drive.driveMargin());
        }
    }
    return a;
}
vector<string> fields(string line){
    istringstream ss(line);vector<string> f;string s;while(getline(ss,s,','))f.push_back(s);
    return f;
}
#ifndef EMBED_EXTRACT
int main(int argc,char**argv){
    string g=argv[1],root="build/cache/profiles/"+g+"/single/";
    ifstream caps("results/"+g+"_capacity.csv");string line;getline(caps,line);
    map<int,LoadLimits> limits;
    while(getline(caps,line)){auto f=fields(line);limits[stoi(f[0])]={uint8_t(stoi(f[1])),uint8_t(stoi(f[2]))};}
    ifstream input("inputs/"+g+"_plus.csv");getline(input,line);
    cout<<"design,slot,empty,load,rmm,prior,complete,first,second,alarm,margin,emptyAngle,loadedAngle,ax,aw,av,at,tailX,tailW,tailV,scatter,drift,spread,limited";
    for(int j=0;j<Readings::count;++j)cout<<",f"<<j;
    cout<<"\n"<<setprecision(9);
    Motion a;
    while(getline(input,line)){
        auto f=fields(line);
        int i=stoi(f[2]),j=stoi(f[0])%32;
        if(!limits.count(i))continue;
        Length l=host::one(root+"approved/"+to_string(i));
        if(j==0){Status e;a=readPair(root,i,-1,e,l);if(!e.full)throw runtime_error("empty incomplete");}
        int e=floor(1000*(stod(f[4])+stod(f[8]))),h=ceil(1000*stod(f[12])),r=lround(1000*stod(f[7]));
        bool prior=limits.at(i).allows(j<2?Cargo::Centered:Cargo::Shifting,e,h,true);
        Status s;Motion b=readPair(root,i,j,s,l);auto &u=s.w[0],&v=s.w[1];
        float x[Readings::count];
        Readings rd={l.metres,float(h)/e,.001f*r};rd.features(a,b,x);
        cout<<i<<","<<j<<","<<e<<","<<h<<","<<r<<","<<prior<<","<<s.full<<","<<s.stop[0]<<","<<s.stop[1]<<","<<max(s.alarms[0],s.alarms[1])<<","<<s.minimum<<","<<a.tail<<","<<b.tail;
        auto rms=[](float a){return sqrtf(max(0.f,a/200));};
        for(float f:{max(u.peakX,v.peakX),max(u.peakW,v.peakW),max(u.peakV,v.peakV),max(u.peakAngle,v.peakAngle),rms(max(u.lastX,v.lastX)),rms(max(u.lastW,v.lastW)),rms(max(u.lastV,v.lastV)),rms(max(u.variance-u.mean*u.mean/200,v.variance-v.mean*v.mean/200)),max(fabs(u.mean-u.prevMean),fabs(v.mean-v.prevMean))/200,fabs(u.mean-v.mean)/200,float(max(u.limited,v.limited))})cout<<","<<f;
        for(float f:x)cout<<","<<f;
        cout<<"\n";
    }
}
#endif
