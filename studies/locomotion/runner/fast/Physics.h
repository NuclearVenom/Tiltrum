#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
using std::clamp;
namespace bench {
constexpr double pi=3.141592653589793, deg=pi/180., dt=.005, gravity=9.81;
enum Field {mass,height,gyration,radius,wheels,torque,free_speed,lag,
    payload,ph,pd,shift,impulse,grip,delay,tilt,gbias,abias,counts,seed,lash,rotor,coulomb,viscous,dead,voltage,sag,rolling,kinetic,
    incline,edge,patch,encoder_side,scale_error,gap_init,extra_noise,asym,nparam};
struct RNG{
    uint32_t s;
    double u(){s^=s<<13;s^=s>>17;s^=s<<5;return (double(s)+.5)/4294967296.-.5;}
    double noise(){return (u()+u()+u()+u())*1.7320508075688772;}
};
struct Load {double d,vd,ad;};
struct Shaft {double y=0,rim=0,rv=0,gap=0,drive=0; bool sliding=false;};
// A reduced pitch, translation and yaw model with independent wheel contact.
// Cross-axis and roll behavior are checked separately in Gazebo.
struct Physics {
    const double *p;
    const double h, m=p[mass], pl=p[payload], r=p[radius], half=std::max(.085,1.55*r),
        M=m+pl+p[wheels], W=.30*p[wheels], R=.5*p[rotor]*M,H=m*p[height]+pl*p[ph],
        J0=m*(p[height]*p[height]+p[gyration]*p[gyration])+pl*p[ph]*p[ph],
        Jz0=(.25*m+p[wheels])*half*half+.34*p[wheels]*r*r,
        sa=sin(p[incline]),ca=cos(p[incline]),normal=.5*M*gravity*ca,
        gapMax=.5*p[lash]*r,initialGap=p[gap_init]*gapMax,
        motorFrac=1-std::exp(-h/p[lag]),quant=2*pi/p[counts];
    Shaft drive[2];
    double th=p[tilt],w=0,v=0,x=0,y=0,yaw=0,zrate=0;
    RNG gen{uint32_t(p[seed])},yawgen{(uint32_t(p[seed])^0x9e3779b9u)|1u};
    double fused=p[tilt]+p[abias]+.08*deg*gen.noise(),th0=fused,biasZ=.32*deg*yawgen.u();
    double oldW=0,oldV=0,hist[6]={};
    explicit Physics(const double* row,int sub=5):p(row),h(dt/sub){
        for(auto& a:drive)a.gap=initialGap;
    }
    Load cargo(double t)const{
        if(!p[shift])return {p[pd],0,0};
        double u=clamp((t-3)/.48,0.,1.),d=p[pd];
        return {d*u*u*u*(10+u*(-15+6*u)),d*30*u*u*(1-u)*(1-u)/.48,
            d*60*u*(1-u)*(1-2*u)/(.48*.48)};
    }
    double error(double t)const{
        double D=pl*cargo(t).d;
        return th+atan2(D,H)-asin(r*M*gravity*sa/(gravity*sqrt(H*H+D*D)));
    }
    void read(int i,float* s){
        double gyro=w+p[gbias]+(.32+p[extra_noise])*deg*gen.noise();
        double a=(v-oldV)/dt;
        double acc=th-atan2(a*ca,gravity+a*sa)+p[abias]+.9*deg*gen.noise();
        if(i)fused+=.5*(oldW+gyro)*dt;
        fused+=dt/1.5*(acc-fused);
        oldW=gyro;oldV=v;
        double q[2];
        for(int k=0;k<2;k++){
            auto &l=drive[k];
            double a=(l.y+p[encoder_side]*(l.gap-initialGap))/r-th+p[tilt];
            q[k]=round(a/quant)*quant;
        }
        double scale=(1+p[scale_error])*r;
        double dist=scale*(.5*(q[0]+q[1])+fused-th0);
        s[0]=fused;s[1]=gyro;s[2]=(dist-hist[i%6])/(dt*6);s[3]=dist;
        s[4]=zrate*cos(th)+biasZ+(.32+p[extra_noise])*deg*yawgen.noise();
        s[5]=scale*(q[1]-q[0])/(2*half);
        hist[i%6]=dist;
    }
    int terrain=0;
    // Wheel-center envelope over a transverse cylinder or a square sill.
    // Only the local tangent enters this 2.5D approximation. No flight or impact.
    double elevation(double at,double &s) const {
        s=0;
        if(terrain<10)return 0;
        double q=terrain==10?at-.58:at-clamp(at,.52,.67);
        double rad=terrain==10?r+.23:r,H=r*(terrain==10?.06:.09);
        if(q*q>=H*(2*rad-H))return 0;
        s=-q/rad;
        return sqrt(rad*rad-q*q)-rad+H;
    }
    void step(const double* cmd,double t) {
        double sa=this->sa,ca=this->ca;
        if(terrain>=10){elevation(x,sa);ca=sqrt(1-sa*sa);}

        Load l=cargo(t+h*.5);
        double P=(t>=3. && t<3.10) ? p[impulse]*10 : 0;
        double sn=sin(th),cs=cos(th),sinr=sn*ca+cs*sa,cosr=cs*ca-sn*sa;
        double a=H*sinr+pl*l.d*cosr,b=H*cosr-pl*l.d*sinr;
        double J=J0+pl*l.d*l.d,inv=1./(M*J-b*b);
        double I=Jz0+m*pow(p[height]*sn,2)+pl*pow(p[ph]*sn+l.d*cs,2);
        double Fx=P-M*gravity*sa*cos(yaw)-.045*M*v+a*w*w+pl*(2*sinr*l.vd*w-cosr*l.ad);
        double T=gravity*(H*sn+pl*l.d*cs)+P*p[height]*cosr-pl*(2*l.d*l.vd*w+p[ph]*l.ad);
        v+=h*(J*Fx-b*T)*inv;w+=h*(M*T-b*Fx)*inv;
        double mu=p[grip]*(x>p[edge]?p[patch]:1.);
        double cap=mu*normal*h;
        for(int k=0;k<2;++k){
            auto& c=drive[k];
            double rated=.5*p[torque]*(1+(k?-1:1)*p[asym]);
            double z=round(255*cmd[k])/255.;
            double head=p[voltage]-p[sag]*fabs(c.drive);
            double req=copysign(std::max(0.,fabs(z)-p[dead])/(1-p[dead]),z);
            req=clamp(clamp(req,-head-c.rv/p[free_speed],head-c.rv/p[free_speed]),-1.,1.);
            c.drive+=motorFrac*(req-c.drive);
            c.rv+=h*(rated*c.drive/r-.5*p[viscous]*c.rv*M)/R;
            c.rv=copysign(std::max(0.,fabs(c.rv)-h*p[coulomb]*rated/(r*R)),c.rv);
            c.rim-=h*normal*p[rolling]/W*clamp(c.rim/.025,-1.,1.);
        }
        // Block impulse solve for each wheel's unilateral clearance and
        // friction constraints. Neighboring wheels couple through v, w and yaw.
        double A=1/R+1/W+r*r*M*inv, B=1/W-r*b*inv, C=1/W+J*inv+half*half/I;
        double mesh[2]={},fric[2]={};bool slide[2]={};
        for(int it=0;it<10;it++){
            double change=0;
            for(int j=0;j<2;++j){
                int k=(it&1)^j;
                auto& c=drive[k];
                double lever=k?half:-half;
                double u=c.rv-c.rim+r*w+A*mesh[k]-B*fric[k];
                double slip=c.rim-v-lever*zrate-B*mesh[k]+C*fric[k];
                double pred=c.gap+h*(u+B*slip/C);
                double gear=(pred-clamp(pred,-gapMax,gapMax))/(h*(A-B*B/C));
                double ground=(slip+B*gear)/C;
                slide[k]=fabs(ground)>cap*(c.sliding?p[kinetic]:1.);
                if(slide[k]){
                    ground=copysign(cap*p[kinetic],ground);
                    pred=c.gap+h*(u+B*ground);
                    gear=(pred-clamp(pred,-gapMax,gapMax))/(h*A);
                }
                double dm=gear-mesh[k],df=ground-fric[k];
                mesh[k]=gear;fric[k]=ground;
                v+=(J*df+b*r*dm)*inv;w+=(-b*df-M*r*dm)*inv;
                c.rim+=(dm-df)/W; c.rv-=dm/R; zrate+=lever*df/I;
                change+=fabs(dm)+fabs(df);
            }
            if(change<1e-10*M)break;
        }
        for(int k=0;k<2;++k){
            auto& c=drive[k]; c.sliding=slide[k];
            c.gap=clamp(c.gap+h*(c.rv-c.rim+r*w),-gapMax,gapMax);
            c.y+=h*c.rim;
        }
        th+=h*w;yaw+=h*zrate;x+=h*v*cos(yaw);y+=h*v*sin(yaw);
    }
};
}
