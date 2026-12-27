#define TUNING
#include "main.cpp"
// Score the fit itself. Fixed settings are identical across robots.
int main(){
    auto data=load("inputs/dev_cal.csv");
    std::vector<float> gs{44,9,13,17,21,25,31,37,54,65,78,95,120,150,190,240};
    int n=data.size(),m=gs.size()*2;
    std::vector<int> r(n*m);
    #pragma omp parallel for schedule(dynamic,4)
    for(int k=0;k<m*n;k++){
        int p=k/n;
        auto &a=data[k%n];
        tw::SingleFit fit;
        float b=gs[p/2];
        fit.robot.balance.initialize({.30f,b,62.f,0});
        fit.robot.balance.suppressChatter(p%2);
        Physics robot(a.p,5);
        float s[6];double buf[16][2]={};
        int nd=int(a.p[delay]);
        for(int i=0;i<2000;i++){
            robot.read(i,s);
            auto u=fit.update(s[0],s[1],s[2],s[3],s[4],s[5]);
            buf[i%16][0]=u.left;buf[i%16][1]=u.right;
            for(int j=0;j<5;j++)robot.step(buf[(i+16-nd)%16],(i*5+j+.00001)*robot.h);
            if(fabs(robot.error((i+1)*dt))>35*deg || hypot(robot.x,robot.y)>3)break;
        }
        tw::Length result;
        r[k]=fit.finish(result);
    }
    std::ofstream log("results/fit_tuning.csv");
    log<<"fixed_drive,early,fit,incomplete,unsafe,unsettled,no_excitation,drift\n";
    int best=-1,winner=-1;
    for(int i=0;i<m;i++){
        int hist[6]={};
        for(int j=0;j<n;j++)++hist[r[i*n+j]];
        log<<gs[i/2]<<","<<i%2;
        for(int x:hist)log<<","<<x;
        log<<"\n";
        if(hist[0]>best){best=hist[0];winner=i;}
    }
    std::ofstream out("src/FitSettings.inc");
    out<<"constexpr float fitDrive="<<gs[winner/2]<<".f;\nconstexpr bool earlySettle="<<(winner%2?"true":"false")<<";\n";
}
