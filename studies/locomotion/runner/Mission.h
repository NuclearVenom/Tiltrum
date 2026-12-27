#pragma once
// HOST ONLY. The on-device library never receives a maneuver ID or simulator pose.
#include "src/Motion.h"
#include <cmath>
#include <algorithm>
#include <sstream>
#include <iomanip>
#include <fstream>
#include <stdexcept>
namespace route {
using std::abs;
constexpr double step=.005,rad=3.141592653589793/180.;
inline int duration(int j){return j==6?12:j==7?16:10;}
struct Cmd {float v=0,z=0; bool brake=false;};
// Trapezoid of unit peak. Area is exactly 'area' in seconds.
inline double trapezoid(double t,double area,double rise){
    return std::max(0.,std::min(1.,std::min(t/rise,(area+rise-t)/rise)));
}
inline Cmd demand(int j,int i) {
    double t=(i+.5)*step-2;
    Cmd c;
    if(t<0)return c;
    if(j==2){
        c.brake=t>=3.;
        c.v=c.brake?0:.4*std::min(t/1.,1.);
    }else if(j==3||j==4){
        double a=j==3?2.:3.;
        c.z=(j==3?90.:-180.)*rad/a*trapezoid(t,a,.65);
    }else if(j==5){
        c.v=.26*trapezoid(t,4.,.8);
        c.z=-90.*rad/2.*trapezoid(t-.95,2.,.8);
    }else if(j==6||j==7){
        double period=j==6?6.:4.5;
        double f=trapezoid(t,period,1.);
        double b=j==7?trapezoid(t-period-1.,period,1.):0.;
        c.z=(f-b)*360.*rad/period;
        c.v=.24*(f+b);
    }else c.v=(j==1?-.25:.25)*trapezoid(t,4.,.8);
    return c;
}
inline tw::MotionDrive::Output update(tw::MotionDrive& m,const float* s,int j,int i){
    auto c=demand(j,i);
    if(c.brake)m.brake();else if(!m.request(c.v,c.z)&&m.healthy())throw std::runtime_error("request rejected");
    return m.tick(s[0],s[1],s[2],s[3],s[4],s[5],true);
}
constexpr const char* header="id,seconds,success,completed,fault,peak_deg,roll_deg,furthest_x,end_xy,end_heading,path_rmse,heading_rmse,speed_rmse,rate_rmse,tail_deg,tail_speed,tail_rate,progress,turn_peak,at_brake,brake_m,brake_time,lift,crossed,guard_pct,max_drive,yaw_scale,min_margin,final_x,final_y,heading,goal_x,goal_y,goal_heading,max_position,physical_stop";
struct Score{
    double rx=0,ry=0,rh=0,rlen=0,prev=0,hd=0,maxturn=0,dx=0,dy=0,ex=0,ey=0,v2=0,r2=0,ang2=0,vel2=0,z2=0;
    double maxPosition=0,peak=0,roll=0,goal=0,progress=0,brakeAt=0,brakeM=0,delay=99,lift=0,far=0,umax=0,gain=1,margin=1;
    double lastX=0,lastY=0,speed=0,rate=0;
    int cnt=0,tail=0,guard=0,ticks=0,dwell=0;
    bool fault=false,hit=false;
    void drive(double l,double r,bool flagged,bool failed,double scale,double reserve){
        if(!std::isfinite(l+r+scale+reserve)||abs(l)>1||abs(r)>1)throw std::runtime_error("invalid command");
        guard+=flagged; fault|=failed;gain=scale;margin=std::min(margin,reserve);
        umax=std::max(umax,std::max(abs(l),abs(r)));
    }
    // Ground truth, sampled AFTER advancing 5 ms under an issued command.
    void sample(int j,int n,double x,double y,double yaw,double error,double phi,double vx,double vy,double height){
        if(!std::isfinite(x+y+yaw+error+phi+vx+vy+height))throw std::runtime_error("invalid state");
        auto c=demand(j,n-1);
        double dr=step*c.z;
        rx+=step*c.v*cos(rh+.5*dr);ry+=step*c.v*sin(rh+.5*dr);rh+=dr;rlen+=abs(c.v)*step;
        double da=std::remainder(yaw-prev,2*M_PI);prev=yaw;hd+=da;
        maxturn=std::max(maxturn,abs(hd));rate=da/step;
        ticks=n;lastX=x;lastY=y;dx=x-rx;dy=y-ry;
        double v=vx*cos(yaw)+vy*sin(yaw);speed=v;
        peak=std::max(peak,abs(error));roll=std::max(roll,abs(phi));
        if(n>400){
            cnt++;ex+=dx*dx+dy*dy;ey+=(hd-rh)*(hd-rh);v2+=(v-c.v)*(v-c.v);r2+=(rate-c.z)*(rate-c.z);
            progress+=step*v*(j==1?-1:1);
        }
        if(n==1000){brakeAt=v;goal=x;}
        if(n>1000){
            brakeM=std::max(brakeM,x-goal);
            if(abs(v)<.06){if(++dwell==50&&delay==99)delay=(n-1049)*step;}else dwell=0;
        }
        if(n>duration(j)*200-200){tail++;ang2+=error*error;vel2+=vx*vx+vy*vy;z2+=rate*rate;}
        far=std::max(far,x);
        if(x>.39&&x<.85)lift=std::max(lift,height);
        maxPosition=std::max(maxPosition,hypot(x,y));
        hit=hit||peak>35*rad||roll>35*rad||maxPosition>3.;
    }
    std::string row(int id,double radius)const{
        int j=id%12;
        bool complete=!fault&&!hit&&ticks==duration(j)*200;
        auto rm=[&](double a){return cnt?sqrt(a/cnt):NAN;};
        auto rms=[&](double a){return tail?sqrt(a/tail):NAN;};
        double dist=hypot(dx,dy),heading=abs(hd-rh);
        bool cross=far>.84 && lift>=(j==10?.025:.04)*radius;
        bool action=(j==3||j==4) ? maxturn>=(j==3?78:168)*rad : progress>=.70*rlen;
        if(j==2)action=action&&brakeAt>=.26&&brakeM<=.34&&delay<=1.8;
        if(j==7)action=action&&maxturn>=330*rad;
        if(j>=10)action=action&&cross;
        bool pass=complete&&action&&dist<=.20&&heading<=12*rad&&rm(ex)<=.18&&rm(ey)<=16*rad&&
            rm(v2)<=.15&&rm(r2)<=.55&&rms(ang2)<=2.5*rad&&rms(vel2)<=.075&&rms(z2)<=.22;
        std::ostringstream o;o<<std::setprecision(8)<<id<<","<<ticks*step<<","<<pass<<","<<complete<<","<<fault;
        for(double a:{peak/rad,roll/rad,far,dist,heading/rad,rm(ex),rm(ey)/rad,rm(v2),rm(r2),rms(ang2)/rad,rms(vel2),rms(z2),progress,maxturn/rad,j==2?brakeAt:NAN,j==2?brakeM:NAN,j==2?delay:NAN,lift,double(j>=10&&cross),100.*guard/std::max(1,ticks),umax,gain,margin,lastX,lastY,hd,rx,ry,rh,maxPosition,double(hit)})o<<","<<a;
        return o.str()+"\n";
    }
    void trace(std::ostream& o,int id,double x,double y){
        o<<id<<','<<ticks*step<<','<<x<<','<<y<<','<<hd<<','<<rx<<','<<ry<<','<<rh<<','<<speed<<','<<rate<<'\n';
    }
};
}
