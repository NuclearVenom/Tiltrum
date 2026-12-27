// Standalone physical consistency checks for the C++ simulation kernel.
#include "simulator.cpp"
#include <cassert>
#include <iostream>
int main() {
    std::cout<<"GuardedBalance state on this host "<<sizeof(GuardedBalance)<<" bytes, sizeof(float) "<<sizeof(float)<<" bytes\n";
    GuardedBalance compact(.065f);
    assert(compact.update(0,0,0,0)==0);
    for(int i=0;i<40;i++) {
        float output=compact.update(i%2?2.f:-2.f,0,0,0);
        assert(output>=-1 && output<=1);
    }
    assert(compact.scale==.15f);
    std::cout<<"OK compact controller zero state, clamp and gain reduction\n";
    double p[nparam]={2.0,.22,.12,.065,.44,1.4,2.8,.012,1.2,.26,.045,0,0,.80,0,0,0,0,1200,9};
    Plant a(p);
    a.s.th=-std::atan(p[payload]*p[pd]/a.H);
    for(int i=0;i<1000;i++) a.step(0,i*.001,.001,1);
    assert(std::abs(a.error(1))<1e-10 && std::abs(a.s.x)<1e-10);
    std::cout<<"OK static off-center equilibrium\n";
    p[payload]=p[pd]=0;
    Plant b(p);
    double h=.001, tau=.12;
    bool slip=b.step(tau/p[torque],0,h,1);
    double J=b.J0,B=b.H,M=b.M+b.W,D=J*M-B*B;
    double ax=tau*(J/b.r+B)/D, aw=-tau*(M+B/b.r)/D;
    assert(!slip && std::abs(b.s.v/h-ax)<1e-10 && std::abs(b.s.w/h-aw)<1e-10);
    assert(std::abs(b.s.ys-b.s.v)<1e-12);
    std::cout<<"OK independent no-slip mass matrix and motor reaction\n";
    p[tilt]=1e-6;
    Plant c(p);
    c.step(0,0,h,1);
    assert(std::abs(c.s.w/h-M*B*g*p[tilt]/D)<1e-11 && c.s.w>0);
    std::cout<<"OK gravity destabilizes the upright pose at the linearized rate\n";
    p[grip]=.05; p[tilt]=0;
    Plant d(p);
    assert(d.step(1,0,h,1) && d.s.ys>d.s.v);
    double f=p[torque]/d.r-d.W*d.s.ys/h;
    assert(std::abs(f-p[grip]*d.M*g)<1e-10);
    std::cout<<"OK traction cap and wheel slip\n";
    // With a prescribed internal cargo motion and no motor torque the horizontal
    // momentum changes only by rolling drag (include wheel rotation as W*y_dot).
    p[payload]=1.2; p[pd]=.045; p[shift]=1; p[grip]=1.0;
    Plant e(p);
    double impulse_drag=0; h=1e-5;
    for(int i=0;i<48000;i++){
        impulse_drag-=.22*e.M*e.s.v*h;
        e.step(0,3+i*h,h,1);
    }
    double bf=e.H*std::cos(e.s.th)-e.pl*p[pd]*std::sin(e.s.th);
    double residual=e.M*e.s.v+e.W*e.s.ys+bf*e.s.w-impulse_drag;
    assert(std::abs(residual)<.0001);
    std::cout<<"OK moving payload momentum residual "<<residual<<" kg m/s\n";
    p[tilt]=.05; p[impulse]=.5;
    Plant left(p); double pm[nparam]; std::copy(p,p+nparam,pm);
    pm[tilt]*=-1; pm[impulse]*=-1; pm[pd]*=-1;
    Plant right(pm);
    for(int i=0;i<430;i++){
        left.step(.10,3+i*.001,.001,.08); right.step(-.10,3+i*.001,.001,.08);
        assert(std::abs(left.s.th+right.s.th)<1e-10 && std::abs(left.s.x+right.s.x)<1e-10);
    }
    std::cout<<"OK mirrored load, impulse and motor response\n";
}
