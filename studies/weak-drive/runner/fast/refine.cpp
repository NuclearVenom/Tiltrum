#define TUNING
#include "main.cpp"
struct Setting{int tick;float ratio,distance,drive;};
struct Score{int trigger=0,unsafe=0,stop=0,fit=0,qualified=0;};
int main(){
    auto a=load("inputs/dev_cal.csv"),b=load("inputs/weakdev_cal.csv");
    std::vector<Setting> settings={{-1,0,100,120}};
    // Second screen. An optional pitch trigger supplements the odometry threshold.
    for(float preset:{8.f,11.f,14.f,18.f,23.f})
       for(float angle:{.10f,.14f,1.f})
          for(float distance:{.060f,.080f,.10f,.12f,.145f})
             settings.push_back({0,angle,distance,preset});
    int n=a.size()+b.size(),m=settings.size();
    std::vector<Score> res(n*m);
    #pragma omp parallel for schedule(dynamic,8)
    for(int k=0;k<n*m;k++){
        auto &s=settings[k/n];auto &r=res[k];auto &z=k%n<(int)a.size()?a[k%n]:b[k%n-a.size()];
        tw::LegacyFit fit;
        Physics robot(z.p,5);
        float v[6];double buf[16][2]={};
        int nd=int(z.p[delay]);
        for(int i=0;i<2000;i++){
            robot.read(i,v);
            if(!r.trigger && ((s.tick==0 && fabsf(v[0])>s.ratio) || fabsf(v[3])>s.distance)){
                r.trigger=1;fit.robot.balance.fallback(s.drive);fit.probing=false;
            }
            if(fabsf(v[0])>=.19f||fabsf(v[3])>=.45f)r.unsafe=1;
            auto u=fit.update(v[0],v[1],v[2],v[3],v[4],v[5]);
            buf[i%16][0]=u.left;buf[i%16][1]=u.right;
            for(int j=0;j<5;j++)robot.step(buf[(i+16-nd)%16],(i*5+j+.00001)*robot.h);
            if(fabs(robot.error((i+1)*dt))>35*deg || hypot(robot.x,robot.y)>3){r.stop=1;break;}
        }
        tw::Length result;
        if(r.unsafe&&s.distance==.12f&&s.ratio==1.f&&s.drive==11.f)std::cerr<<k%n<<" unsafe\n";
        r.fit=(!r.stop&&!r.unsafe&&fit.finish(result)==0);
    }
    std::cout<<"tick,angle,limit,preset,trigger,cutoff,stops,accepted,weak_trigger,weak_cutoff,weak_stops,weak_accepted\n";
    for(int j=0;j<m;j++){
        auto &s=settings[j];std::cout<<s.tick<<","<<s.ratio<<","<<s.distance<<","<<s.drive;
        for(int p=0;p<2;p++){
            Score x;for(int i=p*n/2;i<(p+1)*n/2;i++){auto &r=res[n*j+i];x.trigger+=r.trigger;x.unsafe+=r.unsafe;x.stop+=r.stop;x.fit+=r.fit;}
            std::cout<<","<<x.trigger<<","<<x.unsafe<<","<<x.stop<<","<<x.fit;}
        std::cout<<"\n";}
}
