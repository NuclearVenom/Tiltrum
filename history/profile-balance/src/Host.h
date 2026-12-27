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
       <<sqrt(c.sumAngle/400)<<","<<sqrt(c.sumRate/400)<<","<<sqrt(c.sumSpeed/400)<<","<<sqrt(c.sumDistance/400)<<"\n";
    if(status!=tw::Calibration::Ready)return;
    std::ofstream out(prefix+".bin",std::ios::binary);
    out.write((const char*)&result,sizeof result);out.close();
    auto restored=read(prefix);
    if(std::memcmp(&restored,&result,sizeof result))throw std::runtime_error("Profile roundtrip failed");
}
}
