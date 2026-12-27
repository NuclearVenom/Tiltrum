#pragma once
// Data acquisition for the simulations only. This file never runs on the AVR.
#include "Calibrate.h"
#include <cmath>
#include <string>
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include <cstring>
#include <cstdio>
namespace host {
inline tw::Profile read(const std::string& prefix) {
    tw::Profile p={};
    std::ifstream in(prefix+".bin",std::ios::binary);
    if(!in.read((char*)&p,sizeof p) || in.peek()!=EOF || !p.valid())
        throw std::runtime_error("Invalid profile: "+prefix);
    return p;
}
inline void save(const std::string& prefix,const tw::Calibration& c){
    tw::Profile result={};
    auto status=c.finish(result);
    auto p=c.robot.profile();
    std::ofstream log(prefix+".diag");
    log<<std::setprecision(10)<<int(status)<<","<<c.ticks<<","<<c.robot.balance.updates()<<","
       <<c.robot.yawUpdates()<<","<<p.length<<","<<p.response<<","<<p.yawGain<<","<<p.mismatch<<","
       <<sqrt(c.sumAngle/400)<<","<<sqrt(c.sumRate/400)<<","<<sqrt(c.sumSpeed/400)<<","<<sqrt(c.sumDistance/400)<<","<<c.excited<<","<<c.steering<<"\n";
    if(status!=tw::Calibration::Ready)return;
    std::ofstream out(prefix+".bin",std::ios::binary);
    out.write((const char*)&result,sizeof result);out.close();
    auto restored=read(prefix);
    if(std::memcmp(&restored,&result,sizeof result))throw std::runtime_error("Profile roundtrip failed");
}
}
#include "Qualify.h"
namespace host {
inline void record(const std::string& prefix,const tw::Release& r){
    std::ofstream out(prefix+".release");
    out<<r.ticks<<" "<<int(r.sign)<<" "<<r.fault<<" "<<std::setprecision(10)<<r.angle<<" "<<r.rate<<" "<<r.speed<<" "<<r.position<<"\n";
    if(!out)throw std::runtime_error("release write failed");
}
inline tw::Release fetch(const std::string& path){
    std::ifstream in(path+".release");
    tw::Release r;
    if(!in)return r; // interrupted or fallen
    int sign;
    if(!(in>>r.ticks>>sign>>r.fault>>r.angle>>r.rate>>r.speed>>r.position))throw std::runtime_error("incomplete release");
    r.sign=sign;
    return r;
}
}
namespace host {
inline tw::Length one(const std::string& path){
    tw::Length v={};
    std::ifstream in(path+".bin",std::ios::binary);
    if(!in.read((char*)&v,4)||in.peek()!=EOF||!v.valid())throw std::runtime_error("bad length profile");
    return v;
}
template<class T> inline void save(const std::string& prefix,const T& c){
    tw::Length v={};
    auto status=c.finish(v);auto p=c.robot.profile();
    float expected=tw::fitDrive;
    if constexpr(std::is_same_v<T,tw::SingleFit>)if(c.rescueTick)expected=tw::rescueDrive;
    if(p.response!=expected || p.yawGain!=62 || p.mismatch!=0 || c.robot.yawUpdates()!=0 || c.steering!=0)
        throw std::runtime_error("single calibration adapted another field");
    std::ofstream log(prefix+".diag");
    log<<std::setprecision(10)<<int(status)<<","<<c.ticks<<","<<c.robot.balance.updates()<<",0,"<<p.length<<","<<p.response<<",62,0,"
       <<sqrt(c.sumAngle/400)<<","<<sqrt(c.sumRate/400)<<","<<sqrt(c.sumSpeed/400)<<","<<sqrt(c.sumDistance/400)<<","<<c.excited<<",0\n";
    if(status!=tw::LegacyFit::Ready)return;
    std::ofstream out(prefix+".bin",std::ios::binary);
    out.write((const char*)&v,sizeof v);out.close();
    if(one(prefix).metres!=v.metres)throw std::runtime_error("length round trip failed");
}
}
namespace host {
// Log first crossings at sensor time, including fits that never save a profile.
template<typename T>
inline void event(const std::string& path,const T& c,int i,float th,float x,float u,float v){
    if(fabsf(th)>=.19f||fabsf(x)>=.45f){
        const auto file=path+".limit";
        if(!std::ifstream(file))std::ofstream(file)<<i<<" "<<th<<" "<<x<<"\n";
    }
    if(fabsf(th)>=.52f||fabsf(x)>=.75f){
        const auto file=path+".old";
        if(!std::ifstream(file))std::ofstream(file)<<i<<" "<<th<<" "<<x<<"\n";
    }
    if constexpr(std::is_same_v<T,tw::SingleFit>){
        if(c.rescueTick==i+1)std::ofstream(path+".rescue")<<i<<" "<<th<<" "<<x<<"\n";
        if(c.tripped){
            if(u!=0||v!=0)throw std::runtime_error("motor output after trip");
            if(i==c.ticks)std::ofstream(path+".trip")<<i<<" "<<th<<" "<<x<<"\n";
        }
    }
}
}
#include "Evidence.h"
namespace host {
inline void evidence(const std::string& key,const tw::Evidence& e){
    std::ofstream out(key+".obs",std::ios::binary);
    if(!out.write((const char*)&e,sizeof(e)))throw std::runtime_error("evidence save");
}
inline tw::Evidence evidence(const std::string& key){
    tw::Evidence e;std::ifstream in(key+".obs",std::ios::binary);
    if(!in.read((char*)&e,sizeof(e)))throw std::runtime_error("evidence read");
    return e;
}
}
