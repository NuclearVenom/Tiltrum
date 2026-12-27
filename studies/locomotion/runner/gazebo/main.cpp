// Gazebo Sim server with a synchronous, in-process ROS 2 feedback loop.
#include "ros.hpp"
#include <gz/sim/Server.hh>
#include <gz/sim/ServerConfig.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/common/Console.hh>
#include <algorithm>
#include <fstream>
#include <iostream>
#include <cmath>
#include <stdexcept>
#include <sstream>
#include <iomanip>
#include <filesystem>
#include <chrono>
#include <unistd.h>
namespace sim=gz::sim;
namespace comp=gz::sim::components;
using V=gz::math::Vector3d;
using ECM=sim::EntityComponentManager;
using std::clamp;
using std::string;
using std::to_string;
constexpr double g=9.81,degree=M_PI/180.,dt=.005;
enum Field {mass,height,gyration,radius,wheels,torque,free_speed,lag,
    payload,ph,pd,shift,impulse,grip,delay,tilt,gbias,abias,counts,seed,lash,rotor,coulomb,viscous,dead,voltage,sag,rolling,kinetic,
    incline,edge,patch,encoder_side,scale_error,gap_init,extra_noise,nparam};
struct RNG{
    uint32_t s=1;
    double u(){s^=s<<13;s^=s>>17;s^=s<<5;return (double(s)+.5)/4294967296.-.5;}
    double noise(){return (u()+u()+u()+u())*1.7320508075688772;}
};
struct Shaft {
    sim::Joint joint;
    void init(const sim::Model& model,ECM& e,const string &name,bool drive=true){
        joint=sim::Joint(model.JointByName(e,name));
        if(!joint.Valid(e))throw std::runtime_error("Missing joint "+name);
        joint.EnablePositionCheck(e);joint.EnableVelocityCheck(e);
        if(drive)joint.SetForce(e,{0.});
    }
    double q(const ECM& e)const{
        const auto &a=e.Component<comp::JointPosition>(joint.Entity())->Data();
        return a.empty()?0.:a[0];
    }
    double w(const ECM& e)const{
        const auto &a=e.Component<comp::JointVelocity>(joint.Entity())->Data();
        return a.empty()?0.:a[0];
    }
    void set(ECM& e,double val){joint.SetForce(e,{val});}
};
#include "../Mission.h"
struct Trial {
    route::Score metric;
    int id=0,policy=0,index=0,steps=0;
    double asym=0,p[nparam]={};
    double M=0,ct=1,st=0,r=0,quant=0,alpha=0,force=0,initial=0;
    double th=0,gyro=0,prev_w=0,speed=0,odom=0,hist[6]={},buf[2][16]={};
    double cmd=0,drive[2]={},reserve=0,warning=0,pressure=0;
    double trq[2]={},axial=0,x=0,yaw=0,roll=0,err=0,theta=0,rate=0,z=0;
    double travel=0,peak=0,maxroll=0,maxyaw=0,sumx=0,sumv=0,sume=0,maxgap=0,slipt=0,slip=0,satt=0,minmargin=1,alarms=0,first=-1,onset=-1,peakload=0,maxside=0,load=0,lat=0;
    int end=0,tail=0,frames=0;
    bool failed=false,alarm_prev=false;
    V lastvel,vel;
    sim::Link body,tires[2];
    Shaft drives[2],gaps[2],rail;
    RNG gen,yawgen;
    double wz=0,biasZ=0,gyroZ=0,encYaw=0,headEst=0,left=0,right=0,bhat=0,gL=0,gR=0;
    double peakDrive=0,commonError=0,peakSplit=0,hat2=NAN,hat5=NAN;
    int limited=0;
    double delta=0,deltaRate=0,weak=0,assist=0,trim=0,weakSum=0,maxAssist=0,peakRate=0;
    double target0=NAN,target1=NAN,target2=NAN,est0=NAN,est1=NAN,est2=NAN;
    double tailSq=0,estRms=0;
    int nsamples=0;
    void init(ECM& e,int j,double h){
        index=j;M=p[mass]+p[wheels]+p[payload];r=p[radius];ct=cos(p[incline]);st=sin(p[incline]);
        quant=2*M_PI/p[counts];alpha=1-std::exp(-h/p[lag]);
        gen.s=uint32_t(p[seed]);th=initial=p[tilt]+p[abias]+.08*degree*gen.noise();
        yawgen.s=(uint32_t(p[seed])^0x9e3779b9u)|1u;
        biasZ=.32*degree*yawgen.u();
        auto entity=e.EntityByComponents(comp::Model(),comp::Name("robot"+to_string(j)));
        sim::Model m(entity);
        body=sim::Link(m.LinkByName(e,"body"));
        if(!body.Valid(e))throw std::runtime_error("Missing body");
        body.EnableVelocityChecks(e);
        for(int k=0;k<2;k++){
            drives[k].init(m,e,"drive"+to_string(k));
            gaps[k].init(m,e,"gap"+to_string(k),false);
            tires[k]=sim::Link(m.LinkByName(e,"tire"+to_string(k)));
        }
        if(p[shift])rail.init(m,e,"rail");
        theta=p[tilt];load=p[shift]?0:p[pd];z=r;
    }
    // Position error is relative to the instantaneous static balance angle.
    // State below is used by the plant instrumentation, independently of the ROS controller.
    void observe(const ECM& e,int i){
        if(i>0){
            auto pose=body.WorldPose(e).value();
            auto pos=pose.Pos();auto rot=pose.Rot();
            vel=body.WorldLinearVelocity(e).value();
            auto av=rot.RotateVectorReverse(body.WorldAngularVelocity(e).value());
            theta=rot.Pitch();rate=av.Y();wz=av.Z();yaw=rot.Yaw();roll=rot.Roll();
            x=pos.X()*ct+pos.Z()*st;z=pos.Z()*ct-pos.X()*st;lat=pos.Y()-index*10.;
            axial=vel.X()*ct+vel.Z()*st;
            if(p[shift])load=rail.q(e);
        }
        double H=p[mass]*p[height]+p[payload]*p[ph],D=p[payload]*load;
        err=theta+std::atan2(D,H)-std::asin(clamp(r*M*st/std::hypot(H,D),-1.,1.));
        if(!std::isfinite(err+x+rate+axial+roll+z+lat))throw std::runtime_error("nonfinite dynamics");
        if(i==0||failed)return;
        end=i;
        if(policy==20){
            metric.sample(id%12,i,x,lat,yaw,err,roll,axial,vel.Y(),z-r);
            failed=metric.hit||metric.fault;
            return;
        }
        double dist=std::hypot(x,lat);
        travel=std::max(travel,dist);peak=std::max(peak,std::abs(err));
        maxroll=std::max(maxroll,std::abs(roll));maxyaw=std::max(maxyaw,std::abs(yaw));
        maxside=std::max(maxside,std::abs(lat));peakload=std::max(peakload,std::abs(load));
        if(i>steps-200){tail++;sume+=err*err;sumv+=axial*axial+vel.Y()*vel.Y();sumx+=dist*dist;}
        failed=std::abs(err)>35*degree||std::abs(roll)>35*degree||dist>3;
    }
    void measure(const ECM& e,int i,std::vector<double>& packet){
        gyro=rate+p[gbias]+(.32+p[extra_noise])*degree*gen.noise();
        V acc=(vel-lastvel)/dt;
        double pitch_acc=theta-atan2(acc.X()*cos(yaw)+acc.Y()*sin(yaw),g+acc.Z())+p[abias]+.9*degree*gen.noise();
        if(i)th+=.5*(prev_w+gyro)*dt;
        th+=dt/1.5*(pitch_acc-th);
        prev_w=gyro;lastvel=vel;
        double rel=0,diff=0;
        for(int k=0;k<2;k++){
            double q=drives[k].q(e)+(1-p[encoder_side])*gaps[k].q(e);
            double ticks=std::round(q/quant)*quant;
            rel+=.5*ticks;
            diff+=k==0?-ticks:ticks;
        }
        odom=(1+p[scale_error])*r*(rel+th-initial);
        speed=(odom-hist[i%6])/(dt*6);hist[i%6]=odom;
        encYaw=diff*(1+p[scale_error])*r/(2*std::max(.085,1.55*r));
        gyroZ=wz+biasZ+(.32+p[extra_noise])*degree*yawgen.noise();
        packet.insert(packet.end(),{th,gyro,speed,odom,double(policy),gyroZ,encYaw,double(id)});
    }
    void command(const double *out,int i){
        if(failed)return;
        cmd=out[0];reserve=out[1];warning=out[2];pressure=out[3];
        left=out[4];right=out[5];bhat=out[6];gL=out[7];gR=out[8];limited+=out[9]!=0;headEst=out[10];
        delta=out[11]; deltaRate=out[12]; weak=out[13]; assist=out[14]; trim=out[15];
        if(!std::isfinite(delta+deltaRate+weak+assist+trim))throw std::runtime_error("bad observer");
        weakSum+=weak;maxAssist=std::max(maxAssist,std::abs(assist));
        if(policy==20)metric.drive(left,right,out[9]!=0,out[3]!=0,out[6],reserve);
        double target=err-theta;
        if(i==599){target0=target;est0=delta;}
        if(i==699){target1=target;est1=delta;}
        if(i==899){target2=target;est2=delta;}
        if(i>=600 && i<900)peakRate=std::max(peakRate,std::abs(deltaRate));
        if(i>=900){nsamples++; estRms+=(target-delta)*(target-delta);}
        if(i>=steps-200)tailSq+=(target-delta)*(target-delta);
        if(i==399)hat2=bhat;
        if(i==999)hat5=bhat;
        peakDrive=std::max({peakDrive,std::abs(left),std::abs(right)});
        commonError=std::max(commonError,std::abs(.5*(left+right)-cmd));
        peakSplit=std::max(peakSplit,.5*std::abs(left-right));
        if(!std::isfinite(cmd+reserve+left+right+bhat+gL+gR+headEst)||std::abs(cmd)>1||
           peakDrive>1||commonError>1.e-6)throw std::runtime_error("invalid controller output");
        ++frames;
        minmargin=std::min(reserve,minmargin);
        if(warning){if(first<0)first=i*dt;if(!alarm_prev)onset=i*dt;alarms+=dt;}
        alarm_prev=warning;
        for(int k=0;k<2;k++){
            buf[k][i%16]=k?right:left;
            drive[k]=std::round(buf[k][(i+16-int(p[delay]))%16]*255.)/255.;
        }
    }
    void actuate(ECM& e,int n,double h){
        if(failed) return;
        const double t=n*h;
        double rollv=0.;
        bool saturated=false;
        for(int k=0;k<2;k++){
            double request=std::copysign(std::max(0.,std::abs(drive[k])-p[dead])/(1.-p[dead]),drive[k]);
            double w=drives[k].w(e);
            double head=p[voltage]-p[sag]*std::abs(trq[k]);
            double back=w*r/p[free_speed];
            double target=clamp(clamp(request,-head-back,head-back),-1.,1.);
            if(std::abs(target-request)>1e-8)saturated=true;
            trq[k]+=alpha*(target-trq[k]);
            double T=.5*p[torque]*(1+(k==0?asym:-asym));
            double shaft=T*trq[k]-.5*M*r*r*p[viscous]*w;
            double J=.5*M*p[rotor]*r*r;
            // Static drag cannot reverse a freely spinning shaft within one step.
            double drag=clamp(shaft+J*w/h,-p[coulomb]*T,p[coulomb]*T);
            drives[k].set(e,shaft-drag);
            double tire=r*(w+gaps[k].w(e)+rate);
            rollv+=.5*tire;
            double tau=-.5*M*g*ct*r*p[rolling]*clamp(tire/.025,-1.,1.);
            tires[k].AddWorldWrench(e,V::Zero,V(-sin(yaw)*tau,cos(yaw)*tau,0));
            double q=gaps[k].q(e);
            maxgap=std::max(maxgap,std::abs(p[gap_init]-2*q/p[lash]));
        }
        if(saturated)satt+=h;
        slip=rollv-(axial*cos(yaw)+vel.Y()*sin(yaw));
        if(std::abs(slip)>.10)slipt+=h;
        // A force-driven internal slide transmits the payload reaction through the joint.
        if(p[shift]){
            constexpr double T=.48;
            double s=clamp((t-3)/T,0.,1.),d=p[pd];
            double ref=d*s*s*s*(10+s*(-15+6*s));
            double vref=d*30*s*s*(s-1)*(s-1)/T;
            double aref=d*60*s*(s-1)*(2*s-1)/(T*T);
            double a=aref+6400*(ref-rail.q(e))+150*(vref-rail.w(e))-g*sin(theta);
            rail.set(e,p[payload]*clamp(a,-36.,36.));
        }
        double P=(n>=600*int(std::round(dt/h))&&n<620*int(std::round(dt/h)))?10*p[impulse]:0;
        // Wrench is about axle link origin in world coordinates.
        body.AddWorldWrench(e,V(P*ct-.045*M*vel.X(),-.045*M*vel.Y(),P*st),
                            V(0,P*p[height]*cos(theta+p[incline]),0));
    }
    void save(std::ostream& out)const{
        if(policy==20){out<<metric.row(id,r);return;}
        double rmspos=failed?NAN:sqrt(sumx/tail), rmsvel=failed?NAN:sqrt(sumv/tail);
        double rmsdeg=failed?NAN:sqrt(sume/tail)/degree;
        bool pass=!failed&&travel<=.75&&rmspos<=.10&&rmsvel<=.06&&rmsdeg<=2;
        out<<std::setprecision(10)<<id<<','<<policy<<','<<asym<<','<<pass<<','<<!failed<<','<<end*dt<<','<<travel<<','<<peak/degree
           <<','<<rmspos<<','<<rmsvel<<','<<rmsdeg<<','<<maxroll/degree<<','<<maxyaw/degree<<','<<maxside
           <<','<<maxgap<<','<<peakload<<','<<satt<<','<<slipt<<','<<minmargin<<','<<first
           <<','<<alarms<<','<<(alarm_prev?end*dt-onset:0)<<','<<frames<<','<<hat2<<','<<hat5<<','<<bhat<<','<<gL<<','<<gR
           <<','<<peakDrive<<','<<peakSplit<<','<<limited<<','<<commonError
           <<','<<target0/degree<<','<<est0/degree<<','<<target1/degree<<','<<est1/degree
           <<','<<target2/degree<<','<<est2/degree<<','<<delta/degree<<','<<peakRate/degree
           <<','<<weakSum/frames<<','<<maxAssist<<','<<(nsamples?sqrt(estRms/nsamples)/degree:NAN)
           <<','<<(failed?NAN:sqrt(tailSq/200)/degree)<<'\n';
    }
};
struct Experiment:sim::System,sim::ISystemPreUpdate {
    Bridge& bus;
    std::vector<Trial> trials;
    std::ofstream trace,poses;
    int sub,frames,n=0;
    double h;
    Experiment(Bridge&b,const string& base,int nsub,int frames_,bool log):
        bus(b),sub(nsub),frames(frames_),h(dt/sub){
        std::ifstream f(base+".dat");
        Trial tr;tr.steps=frames;
        while(f>>tr.id>>tr.policy>>tr.asym){
            for(auto &field:tr.p)if(!(f>>field))throw std::runtime_error("invalid case data");
            if(tr.policy==20&&tr.id<60&&!poses.is_open())poses.open(base+".poses");
            trials.push_back(tr);
        }
        if(trials.empty())throw std::runtime_error("empty manifest");
        if(log){
            trace.open(base+".trace");
            trace<<"id,active,sec,x,y,z,pitch,gyro_true,error_rad,yaw,roll,load,filtered,gyro,odom,speed,command,margin,warning,gap,rotor_speed,tire_rate,slip,rail,pressure,gyro_z,encoder_yaw,left,right,bhat,gL,gR,heading,tilt_offset,offset_rate,weak,assist,trim\n";
        }
    }
    void PreUpdate(const sim::UpdateInfo& info, ECM& e)override{
        if(info.paused)return;
        if(n==0){
            double actual=std::chrono::duration<double>(info.dt).count();
            if(std::abs(actual-h)>1.1e-9)throw std::runtime_error("physics time step mismatch: "+to_string(actual));
            for(unsigned j=0;j<trials.size();++j)trials[j].init(e,j,h);
        }
        if(n%sub==0){
            int i=n/sub;
            std::vector<double> input={i*dt};input.reserve(NIN*trials.size()+1);
            for(auto &tr:trials){
                if(!tr.failed){
                    tr.observe(e,i);
                    if(poses.is_open()&&tr.id<60&&i>0&&i%10==0)tr.metric.trace(poses,tr.id,tr.x,tr.lat);
                }
                if(tr.failed)input.insert(input.end(),{0.,0.,0.,0.,-1.,0.,0.,double(tr.id)});
                else tr.measure(e,i,input);
            }
            if(i<frames){
                auto reply=bus.step(input);
                for(unsigned j=0;j<trials.size();j++){
                    auto &tr=trials[j];
                    tr.command(&reply[1+NOUT*j],i);
                    if(trace.is_open()&&!tr.failed)
                        trace<<std::setprecision(17)<<tr.id<<','<<tr.policy<<','<<i*dt<<','<<tr.x<<','<<tr.lat<<','<<tr.z<<','<<tr.theta<<','<<tr.rate<<','<<tr.err<<','<<tr.yaw<<','<<tr.roll<<','<<tr.load<<','<<tr.th<<','<<tr.gyro<<','<<tr.odom<<','<<tr.speed<<','<<tr.cmd<<','<<tr.reserve<<','<<tr.warning<<','<<tr.gaps[0].q(e)<<','<<tr.drives[0].w(e)<<','<<tr.drives[0].w(e)+tr.gaps[0].w(e)<<','<<tr.slip<<','<<tr.peakload<<','<<tr.pressure<<','<<tr.gyroZ<<','<<tr.encYaw<<','<<tr.left<<','<<tr.right<<','<<tr.bhat<<','<<tr.gL<<','<<tr.gR<<','<<tr.headEst<<','<<tr.delta<<','<<tr.deltaRate<<','<<tr.weak<<','<<tr.assist<<','<<tr.trim<<'\n';
                }
            }
        }
        if(n<frames*sub) for(auto &tr:trials)tr.actuate(e,n,h);
        n++;
    }
};
int main(int argc,char**argv){
    if(argc<5){std::cerr<<"Usage: balance substeps seconds log batch_prefix ...\n";return 2;}
    const int sub=std::stoi(argv[1]),frames=std::stoi(argv[2])*200;
    const bool log=std::stoi(argv[3])>0;
    gz::common::Console::SetVerbosity(2);
    Bridge bus("/balance_"+to_string(getpid()));
    for(int arg=4;arg<argc;arg++){
        string base=std::filesystem::absolute(argv[arg]);
        auto start=std::chrono::steady_clock::now();
        sim::ServerConfig cfg;
        cfg.SetSdfFile(base+".sdf");
        sim::Server srv(cfg);
        srv.SetUpdatePeriod(std::chrono::nanoseconds(0));
        bus.reset();
        auto test=std::make_shared<Experiment>(bus,base,sub,frames,log);
        if(!srv.AddSystem(test).value_or(false))throw std::runtime_error("add system failed");
        if(!srv.Run(true,frames*sub+1,false)||test->n!=frames*sub+1)throw std::runtime_error("incomplete Gazebo run");
        std::ofstream out(base+".tmp");
        for(auto &tr:test->trials)tr.save(out);
        out.close();
        std::filesystem::rename(base+".tmp",base+".csv");
        std::cerr<<base<<" cases "<<test->trials.size()<<" elapsed "<<std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count()<<" s\n";
    }
}
