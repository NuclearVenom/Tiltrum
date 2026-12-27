// Diagnostic replay of one previously failed fit and one low-authority cutoff.
#define TUNING
#include "main.cpp"
template<class Controller>
void record(const Input &a, const std::string& tag, const char *name){
    Controller c;
    Physics sim(a.p,5);
    int delay_ticks=int(a.p[delay]);
    double queue[16][2]={};
    float s[6];
    for(int i=0;i<2000;++i){
        sim.read(i,s);
        auto u=c.update(s[0],s[1],s[2],s[3],s[4],s[5]);
        bool switched=false,trip=false;
        if constexpr(std::is_same_v<Controller,tw::SingleFit>){switched=c.rescueTick;trip=c.tripped;}
        std::cout<<tag<<","<<a.id/7<<","<<name<<","<<i*dt<<","<<sim.error(i*dt)/deg<<","<<s[0]/deg<<","<<s[3]<<","<<s[1]<<","<<u.common<<","<<c.robot.balance.estimatedLength()<<","<<switched<<","<<trip<<"\n";
        queue[i%16][0]=u.left;queue[i%16][1]=u.right;
        for(int j=0;j<5;j++)sim.step(queue[(i+16-delay_ticks)%16],(i*5+j+.00001)*sim.h);
        if(fabs(sim.error((i+1)*dt))>35*deg || hypot(sim.x,sim.y)>3)break;
    }
}
int main(int argc,char**argv){
    if(argc!=3)return 1;
    std::cout<<"panel,design,method,seconds,true_pitch_deg,sensed_pitch_deg,odometry_m,rate_rad_s,drive,length,switched,tripped\n";
    for(int j=0;j<2;++j){
        std::string panel=j?"fault":"fresh";
        auto a=load("inputs/"+panel+"_cal.csv").at(atoi(argv[j+1]));
        record<tw::LegacyFit>(a,panel,"legacy");
        record<tw::SingleFit>(a,panel,"single");
    }
}
