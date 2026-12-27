// Planar two-wheeled inverted pendulum. SI units, positive pitch tilts forward.
// Build instructions, equations and conventions are in README.md.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <array>
#include "guarded_balance.hpp"
#include "recover.hpp"
using std::clamp;

namespace {
constexpr double g=9.81, deg=M_PI/180, dt=.005;
enum Params {mass,height,gyration,radius,wheels,torque,free_speed,lag,
             payload,ph,pd,shift,impulse,grip,delay,tilt,gbias,abias,counts,seed,lash,rotor,coulomb,viscous,dead,voltage,sag,rolling,kinetic,
             incline,edge,patch,encoder_side,scale_error,gap_init,extra_noise,nparam};
enum Metrics {survived,parked,time_alive,max_range,peak_error,rms_error,rms_speed,
              rms_position,rms_cmd,sat_sec,slip_sec,loss,settle,control_total,slack,impacts,estL,estB,learning,modelL,modelB,headroom_sec,abs_free,impulse2,min_margin,first_alarm,last_alarm,alarm_time,first_early,last_early,pressure_sec,warn_events,near_warn,end_lead,tilt_lead,margin100,nout};
constexpr int ntrace=30;
struct RNG {
    uint32_t s;
    double u() {
        s^=s<<13; s^=s>>17; s^=s<<5;
        return (double(s)+0.5)/4294967296.-.5;
    }
    double noise() {return (u()+u()+u()+u())*1.7320508075688772;} // unit standard deviation
};
struct Load {double d=0,vd=0,ad=0;};
inline Load cargo(const double *p, double t) {
    if(p[shift]==0) return {p[pd],0,0};
    constexpr double T=.48;
    double s=clamp((t-3.)/T,0.,1.),d=p[pd];
    return {d*s*s*s*(10+s*(-15+6*s)),d*30*s*s*(s-1)*(s-1)/T,
            d*60*s*(s-1)*(2*s-1)/(T*T)};
}
struct State {double x=0,v=0,th=0,w=0,y=0,ys=0,trq=0,motor_delta=0;};
struct Plant {
    const double *p;
    const double m=p[mass], r=p[radius], pl=p[payload], M=m+pl+p[wheels],
        W=.60*p[wheels], H=m*p[height]+pl*p[ph],
        J0=m*(p[height]*p[height]+p[gyration]*p[gyration])+pl*p[ph]*p[ph],
        limit=p[grip]*M*g;
    State s;
    double initial_gap=0;
    explicit Plant(const double *par):p(par) {s.th=p[tilt]; gap=initial_gap=p[gap_init]*half_gap;}
    #include "drivetrain.inc"
    inline double error(double t) const {double D=pl*cargo(p,t).d;
        return s.th+std::atan2(D,H)-std::asin(r*M*sa/std::sqrt(H*H+D*D));}
    inline bool step(double cmd,double t,double h,double motor_frac) {
        if(p[lash]>=0) return detailed(cmd,t,h,motor_frac);
        Load l=cargo(p,t+.5*h);
        double force=(t>=3. && t<3.10) ? p[impulse]/.10 : 0;
        // Current loop with voltage headroom at speed and first order torque lag.
        double back=(s.ys-r*s.w)/p[free_speed];
        double req=clamp(clamp(cmd,-1.-back,1.-back),-1.,1.);
        s.trq+=motor_frac*(p[torque]*req-s.trq);
        double sn=std::sin(s.th), cs=std::cos(s.th);
        double a=H*sn+pl*l.d*cs, b=H*cs-pl*l.d*sn, J=J0+pl*l.d*l.d;
        double det=M*J-b*b;
        double fx=force-.22*M*s.v + a*s.w*s.w + pl*(2*sn*l.vd*s.w-cs*l.ad);
        double tq=g*a-s.trq+force*p[height]*cs-pl*(2*l.d*l.vd*s.w+p[ph]*l.ad);
        double x0=(J*fx-b*tq)/det;
        // Impulse to impose rolling at the next velocity update, friction limited.
        double f0=((s.ys-s.v)/h + s.trq/(r*W)-x0)/(1/W+J/det);
        double f=clamp(f0,-limit,limit);
        double ax=x0+J*f/det, aw=(M*tq-b*(fx+f))/det, ay=(s.trq/r-f)/W;
        s.x+=h*(s.v+.5*h*ax); s.v+=h*ax;
        s.th+=h*(s.w+.5*h*aw); s.w+=h*aw;
        s.y+=h*(s.ys+.5*h*ay); s.ys+=h*ay;
        return std::abs(f0)>limit;
    }
};
struct Measurements {double th,w,x,v;};
struct Sensors {
    RNG gen;
    double th,th0,rel0,quant,prev_w=0,last_v=0;
    std::array<double,6> hist{};
    explicit Sensors(const double*p):gen{uint32_t(p[seed])},th(p[tilt]+p[abias]+.08*deg*gen.noise()),
        th0(th), rel0(-p[tilt]),quant(2*M_PI/p[counts]) {}
    Measurements read(const State&s,const double*p,int i) {
        double w=s.w+p[gbias]+(.32+p[extra_noise])*deg*gen.noise();
        // Axle IMU. Horizontal acceleration also tilts the apparent gravity vector.
        double acc=s.th-std::atan2((s.v-last_v)/dt*std::cos(p[incline]),g+(s.v-last_v)/dt*std::sin(p[incline]))+p[abias]+.9*deg*gen.noise();
        if(i) th+=.5*(prev_w+w)*dt;
        th+=dt/1.5*(acc-th);
        prev_w=w; last_v=s.v;
        double rel=std::round(((s.y+p[encoder_side]*s.motor_delta)/p[radius]-s.th-rel0)/quant)*quant;
        double x=(1.+p[scale_error])*p[radius]*(rel+th-th0);
        double v=(x-hist[i%6])/(dt*6);
        hist[i%6]=x;
        return {th,w,x,v};
    }
};
// The controller has NO access to simulated physical properties except wheel radius.
struct Controller {
    Recovery adaptive;
    GuardedBalance compact;
    explicit Controller(float r):compact(r) {}
    double integral=0, bias=0, z=0, gain=1, prev_u=0;
    int direction=0, last_peak=-500, reversals=0;
    // Scalar regularized estimate of angular response to motor drive.
    double rate0=0,cmdsum=0,asum=0,den=0,num=0,drive=0;
    double run(int type, const double *k, Measurements a, double r,int i) {
        if(type>=9) {
            float u;
            if(type>=21){
                if(type==21){
                    float fit[14]; std::copy(k,k+14,fit);
                    u=adaptive.adjust(a.th,a.w,a.v,a.x,fit);
                } else u=adaptive.recover(a.th,a.w,a.v,a.x,type!=23,type!=25);
            } else if(type>=15){
                if(type==15) {
                    float fit[14]; std::copy(k,k+14,fit);
                    u=adaptive.control(a.th,a.w,a.v,a.x,fit,true,true);
                } else u=adaptive.predict(a.th,a.w,a.v,a.x,type!=18 && type!=19,type!=17 && type!=19);
            }
            else if(type>=11) u=adaptive.update(a.th,a.w,a.v,a.x,type!=12 && !(type==14 && i>=500));
            else {
                float fit[14];
                std::copy(k,k+14,fit);
                u=adaptive.step(a.th,a.w,a.v,a.x,fit,type!=10);
            }
            bias=adaptive.offset; gain=adaptive.scale; return u;
        }
        if(type==7 || type==8) {
            double u=compact.update(a.th,a.w,a.v,a.x);
            gain=compact.scale; bias=compact.integral*compact.ki/compact.kp;
            return u;
        }
        if(type==3 || type==6) { // Position integral with conditional anti-windup
            if(std::abs(prev_u)<.98 || a.x*prev_u<0)
                integral=clamp(integral+dt*a.x,-.25*k[0]/k[4],.25*k[0]/k[4]);
            bias=integral*k[4]/k[0];
        }
        if(type==4 || type==5) { // Momentum balance observer of the gravity offset.
            double y=((1+5.2*r)*a.v+(k[5]+r)*a.w)/g;
            if(!i) z=y;
            double f=1/(k[4]+dt);
            bias=clamp((y-z)*f,-.25,.25);
            z+=dt*f*(y-z+k[4]*a.th);
        }
        if(type==5) {
            // Learn one multiplier, not four plant parameters. Non-overlapping
            // 50 ms windows reduce noise from differentiating the gyroscope.
            drive+=dt/(.014+dt)*(clamp(prev_u,-1.,1.)-drive);
            if(i) {cmdsum+=drive*dt; asum+=(a.th+bias)*dt;}
            if(i%10==0) {
                if(i>0) {
                    double phi=60*cmdsum, target=49*asum-(a.w-rate0);
                    den*=.967; num*=.967;
                    if(std::abs(phi)>.045 && std::abs(prev_u)<.98) {
                        den+=phi*phi; num+=phi*target;
                    }
                    double scale=clamp((num+.25)/(den+.25),.35,2.8);
                    gain+=.28*(clamp(1.+k[6]*(1./scale-1.),.55,1.9)-gain);
                }
                rate0=a.w; cmdsum=asum=0;
            }
        }
        if(type==6) {
            // Schmitt trigger on the applied request. Three large rapid reversals
            // in a row lower loop gain. Slowly restore it while commands are quiet.
            int sign=(prev_u>.28)-(prev_u<-.28);
            if(sign && sign!=direction) {
                reversals=(i-last_peak<=22 ? reversals+1 : 0);
                direction=sign; last_peak=i;
                if(reversals>=3) {
                    gain=std::max(.15,.74*gain);
                    reversals=0;
                }
            }
            if(i-last_peak>140) gain+=dt/14*(1.-gain);
        }
        prev_u=gain*(k[0]*(a.th+bias)+k[1]*a.w+k[2]*a.v+k[3]*a.x);
        return clamp(prev_u,-1.,1.);
    }
};

void simulate(const double*p,int type,const double*k,int n,int sub,double*out,double*trace) {
    std::fill(out,out+nout,0.);
    Plant robot(p); Sensors sensor(p); Controller c(type==8 ? .070f : float(p[radius]));
    double h=dt/sub, lag_frac=1-std::exp(-h/p[lag]);
    double delay_buffer[16]={}, maxx=0, peak=0, sum=0, sum_u=0, sat=0, slip=0;
    double pos=0, speed=0, err=0, last_outside=0, lastcmd=0, variation=0;
    int done=0, tail=0, nd=int(p[delay]);
    bool was=false;
    bool recent[101]={};
    float sampled[101]={};
    int onset=-1, tilt_onset=-1;
    out[min_margin]=1;
    out[first_alarm]=out[last_alarm]=out[first_early]=out[last_early]=-1;
    double event=p[shift]?3.48:(p[impulse]!=0?3.10:0.);
    for(int i=0;i<n;i++) {
        Measurements m=sensor.read(robot.s,p,i);
        double cmd=c.run(type,k,m,p[radius],i);
        double t=i*dt, e=robot.error(t), x=robot.s.x, v=robot.s.v;
        auto &monitor=c.adaptive;
        if(type>=21){
            out[min_margin]=std::min(out[min_margin],double(monitor.margin));
            if(monitor.warning){
                if(!was){ out[warn_events]++; onset=i; }
                if(out[first_alarm]<0)out[first_alarm]=t;
                out[last_alarm]=t;
                out[alarm_time]+=dt;
            }
            was=monitor.warning;
            recent[i%101]=was;
            sampled[i%101]=monitor.margin;
            if(std::abs(m.th)>15*deg) {
                if(tilt_onset<0) tilt_onset=i;
            } else tilt_onset=-1;
            if(monitor.margin<.25f) {
                if(out[first_early]<0)out[first_early]=t;
                out[last_early]=t;
            }
            out[pressure_sec]+=dt*monitor.pressure;
        }
        if(trace) {
            double row[ntrace]={t,x,v,robot.s.th/deg,e/deg,m.th/deg,cmd,robot.s.trq,
                c.bias/deg,c.gain,robot.s.ys-v,m.x,robot.gap/p[radius]/deg,robot.contact*p[radius],
                c.adaptive.length,c.adaptive.response,double(c.adaptive.updates),m.v,m.w,c.adaptive.demand,c.adaptive.free_load,c.adaptive.play,
                c.adaptive.forecast,c.adaptive.limit,monitor.margin,monitor.needed,monitor.authority,
                monitor.mismatch,monitor.pressure,double(monitor.warning)};
            std::copy(row,row+ntrace,trace+ntrace*i);
        }
        sum_u+=cmd*cmd; variation+=std::abs(cmd-lastcmd); lastcmd=cmd;
        if(std::abs(cmd)>.99) sat+=dt;
        delay_buffer[i%16]=cmd;
        // Diagnostic 13/14 reduce available drive after 2.5 seconds.
        double applied=delay_buffer[(i+16-nd)%16];
        if((type==13 || type==14 || type==20 || type==24) && i>=500) applied*=.65;
        for(int j=0;j<sub;j++) {
            if(robot.step(applied,(double(i*sub+j)+.00001)*h,h,lag_frac)) slip+=h;
            out[headroom_sec]+=h*robot.clipped;
            out[abs_free]+=h*std::abs(robot.rotor_v-robot.s.ys+robot.r*robot.s.w);
            out[impulse2]+=robot.collision;
        }
        done=i+1;
        x=robot.s.x; v=robot.s.v; e=robot.error(done*dt);
        double dx=std::abs(x), de=std::abs(e), dv=std::abs(v);
        maxx=std::max(maxx,dx); peak=std::max(peak,de);
        if(dx>.10 || dv>.06 || de>2*deg) last_outside=done*dt;
        if(i>=n-200) {pos+=x*x; speed+=v*v; err+=e*e; tail++;}
        double stage=de/.08+.50*dv/.26+.42*dx/.16+.12*cmd*cmd;
        sum+=std::min(stage,12.);
        // A run outside the pitch or track limit is terminated.
        if(de>35*deg || dx>3 || !std::isfinite(e)) break;
    }
    // Retrospective warning scores only. No future data enter control.
    if(type>=21){
        for(int j=20;j<=100 && j<=done;++j)
            if(recent[(done-j)%101]) out[near_warn]=1;
        out[end_lead]=was?(done-onset)*dt:0;
        out[tilt_lead]=tilt_onset<0?0:(done-tilt_onset)*dt;
        out[margin100]=done>=20 ? sampled[(done-20)%101]:NAN;
    }
    bool ok=done==n && peak<=35*deg && maxx<=3;
    out[survived]=ok; out[time_alive]=done*dt; out[max_range]=maxx; out[peak_error]=peak/deg;
    out[rms_cmd]=std::sqrt(sum_u/done); out[sat_sec]=sat; out[slip_sec]=slip;
    out[slack]=robot.slack_time; out[impacts]=robot.touches;
    out[estL]=c.adaptive.length; out[estB]=c.adaptive.response; out[learning]=c.adaptive.updates;
    double m0=robot.M+robot.W,j=robot.J0,b=robot.H,r=robot.r,det=j*m0-b*b;
    out[modelL]=(j+b*r)/(b+m0*r);
    out[modelB]=(b+m0*r)*(p[torque]/r)/(det+(p[lash]<0 ? 0 : robot.R)*(j+2*r*b+m0*r*r));
    out[control_total]=variation/(done*dt);
    if(ok) {
        out[rms_error]=std::sqrt(err/tail)/deg;
        out[rms_speed]=std::sqrt(speed/tail);
        out[rms_position]=std::sqrt(pos/tail);
        out[parked]=maxx<=.75 && out[rms_error]<=2 && out[rms_speed]<=.06 && out[rms_position]<=.10;
        out[settle]=last_outside>dt*(n-100)?NAN:std::max(0.,last_outside-event);
    } else {
        out[rms_error]=out[rms_speed]=out[rms_position]=out[settle]=NAN;
    }
    // Continuous design objective. Penalties are separate from the binary validation test.
    out[loss]=sum/n+.35*sum_u/done+.7*sat/(dt*done)+.30*std::min(4.,maxx/.40)+.004*variation/(done*dt)
        + (ok ? std::min(6.,out[rms_error]*.23+out[rms_speed]*8+out[rms_position]*5)
              : 10+5*(1.-double(done)/n));
}
}
extern "C" void batch(const double*params,int cases,const double*gains,int designs,int type,
                       int n,int sub,double*results,double*trace) {
    #pragma omp parallel for schedule(static) if(cases*designs>3) num_threads(4)
    for(int q=0;q<cases*designs;++q)
        simulate(params+(q%cases)*nparam,type,gains+(q/cases)*14,n,sub,results+q*nout,trace);
}
