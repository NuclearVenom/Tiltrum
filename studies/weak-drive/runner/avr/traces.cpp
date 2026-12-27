// Generate physical input streams for the AVR instruction harness from the development set.
// The common input for all five runtime controllers follows the single-profile trajectory.
#define TUNING
#include "../fast/main.cpp"
#include "../src/Commission.h"
#include "../src/Single.h"
#include <cstring>
using namespace std;
struct Frame{float v[8];}; using Stream=vector<Frame>;
string dst;
template<class P> void writeFile(const string& name,const P& payload,const Stream& frames){
    ofstream out(dst+"/"+name+".raw",ios::binary);
    unsigned char prefix[17]={};memcpy(prefix+1,&payload,sizeof payload);
    out.write((const char*)prefix,17);
    out.write((const char*)frames.data(),frames.size()*sizeof(Frame));
    if(!out)throw runtime_error("output");
}
template<class Handler> bool simulate(const Input& a,int n,Stream& frames,Handler tick){
    Physics sim(a.p);double buf[16][2]={};int d=int(a.p[delay]);
    for(int i=0;i<n;i++){
        Frame f={};float* s=f.v;sim.read(i,s);
        auto m=tick(s);s[6]=m.left;s[7]=m.right;frames.push_back(f);
        buf[i%16][0]=m.left;buf[i%16][1]=m.right;
        for(int j=0;j<5;j++)sim.step(buf[(i+16-d)%16],(i*5+j+.00001)*sim.h);
        if(fabs(sim.error((i+1)*dt))>35*deg || hypot(sim.x,sim.y)>3)return false;
    }
    return true;
}
template<class T> auto act(T& c,const float* s){return c.update(s[0],s[1],s[2],s[3],s[4],s[5]);}
template<class T> void reference(T& c,Stream& f){
    for(auto& frame:f){auto m=act(c,frame.v);frame.v[6]=m.left;frame.v[7]=m.right;}
}
template<class T,class P,class Fit> bool commission(const Input* a,P& p,Stream& f,Stream& cal){
    T c;
    for(int j=0;j<3;j++){
        if(!c.arm(j==0?T::Fit:j==1?T::Front:T::Back))return false;
        if(!simulate(a[j],j?1200:2000,f,[&](float*s){return c.tick(s[0],s[1],s[2],s[3],s[4],s[5],true);}))return false;
        if(c.stage()==T::Failed)return false;
    }
    if(!c.publish(p))return false;
    cal=Stream(f.begin(),f.begin()+2000);
    Fit fit;reference(fit,cal);P check;
    if(fit.finish(check)!=Fit::Ready || memcmp(&p,&check,sizeof p))throw runtime_error("fit disagreement");
    return true;
}
#ifndef VERIFY
int main(int argc,char**argv){
    if(argc!=2)return 2;dst=argv[1];
    auto a=load("inputs/dev_cal.csv"),b=load("inputs/dev_front.csv"),c=load("inputs/dev_back.csv"),d=load("inputs/dev_deploy.csv");
    int baseline=0,rescued=0;
    cout<<"design,rescue_tick,profile_m,runtime_replayed\n";
    for(size_t i=0;i<a.size()&&(baseline<2||rescued<3);i++){
        Input steps[]={a[i],b[i],c[i]};
        tw::Length one; Stream f1,c1;
        if(!commission<tw::SingleCommission,tw::Length,tw::SingleFit>(steps,one,f1,c1))continue;
        tw::SingleFit check;reference(check,c1);bool r=check.rescueTick;
        if((r&&rescued>=3)||(!r&&baseline>=2))continue;
        Stream deploy[7];bool ok=true;
        for(int j=0;j<7;j++){
            tw::SingleDrive driver;
            if(!driver.begin(one))return 4;
            ok=ok&&simulate(d[7*i+j],2000,deploy[j],[&](float*s){return act(driver,s);});
        }
        if(!r&&!ok)continue;
        auto id="_"+to_string(i);
        writeFile("onefit"+id,one,c1);
        writeFile("commission1"+id,one,f1);
        if(!r)for(int j=0;j<7;j++)writeFile("single"+id+"_"+to_string(j),one,deploy[j]);
        cout<<i<<","<<check.rescueTick<<","<<one.metres<<","<<!r<<"\n";if(r)rescued++;else baseline++;
    }
    // Inject a threshold crossing and verify sticky rejection and disarm on AVR.
    for(int i=0;i<4;i++){
        Stream f;
        tw::SingleCommission guard;
        guard.arm(tw::SingleCommission::Fit);
        for(int k=0;k<48;k++){
            Frame frame={};float *s=frame.v;
            if(k==10)s[3]=.121f;
            if(k==30)s[i<2?0:3]=(i%2?1.f:-1.f)*(i<2?.19f:.45f);
            auto m=guard.tick(s[0],s[1],s[2],s[3],s[4],s[5],true);
            if(k>=30 && (guard.running()||m.left||m.right))return 5;
            s[6]=m.left;s[7]=m.right;f.push_back(frame);
        }
        string n="commission1_stop"+to_string(i);writeFile(n,tw::Length{},f);
        fstream file(dst+"/"+n+".raw",ios::binary|ios::in|ios::out);file.put(1);
    }
    if(baseline!=2||rescued!=3)return 3;
}
#endif
