#include "simulator.cpp"
#include <cassert>
#include <iostream>
int main(){
 double p[nparam]={2,.22,.12,.065,.44,1.4,2.8,.012,1.2,.26,.045,0,0,.80,0,0,0,0,1200,9};
 p[voltage]=1;p[kinetic]=.78;p[patch]=1;p[rotor]=.125;
 Plant a(p); a.s.th=-std::atan(p[payload]*p[pd]/a.H);
 for(int i=0;i<1000;i++) a.step(0,i*.001,.001,1);
 assert(std::abs(a.error(1))<1e-9 && std::abs(a.s.x)<1e-9);
 std::cout<<"PASS static off-center equilibrium\n";
 p[payload]=p[pd]=0;
 Plant b(p);
 double h=.0005, tau=p[torque]*30/255.;
 bool slip=b.step(30./255.,0,h,1);
 double J=b.J0+b.R*b.r*b.r,B=b.H-b.R*b.r,M=b.M+b.W+b.R,D=J*M-B*B;
 double ax=tau*(J/b.r+B)/D, aw=-tau*(M+B/b.r)/D;
 assert(!slip && std::abs(b.s.v/h-ax)<1e-9 && std::abs(b.s.w/h-aw)<1e-9);
 assert(std::abs(b.s.ys-b.s.v)<1e-12);
 std::cout<<"PASS independently reduced inertia matrix with engaged gears\n";
 p[tilt]=1e-6;
 Plant c(p); c.step(0,0,h,1);
 assert(std::abs(c.s.w/h-M*c.H*g*p[tilt]/D)<1e-11 && c.s.w>0);
 std::cout<<"PASS unstable upright linearization\n";
 p[grip]=.035; p[tilt]=0;
 Plant d(p);
 assert(d.step(1,0,h,1) && d.s.ys>d.s.v);
 double f=d.contact-d.W*d.s.ys/h;
 assert(std::abs(f-p[grip]*p[kinetic]*d.normal)<1e-9);
 std::cout<<"PASS sliding traction limit\n";
 p[lash]=deg;p[grip]=.8;
 Plant e(p); e.step(.55,0,h,1);
 assert(e.contact==0 && e.s.ys==0 && e.rotor_v>0);
 int contact1=0, contact2=0;
 for(int i=1;i<300;i++){
     e.step(i<60?.55:-.55,i*h,h,1);
     assert(std::abs(e.gap)<=e.half_gap+1.e-11);
     if(e.contact>0 && !contact1) contact1=i;
     if(e.contact<0 && !contact2) contact2=i;
 }
 assert(contact1>0 && contact1<60 && contact2>60);
 std::cout<<"PASS free travel and contact after direction reversal\n";
 p[lash]=0;p[grip]=1;p[payload]=1.2;p[pd]=.045;p[shift]=1;
 Plant q(p);
 double impulse_drag=0; h=1e-5;
 for(int i=0;i<48000;i++){
    impulse_drag-=.045*q.M*q.s.v*h;
    q.step(0,3+i*h,h,1);
 }
 double bf=q.H*std::cos(q.s.th)-q.pl*p[pd]*std::sin(q.s.th);
 double residual=q.M*q.s.v+q.W*q.s.ys+q.R*q.rotor_v+bf*q.s.w-impulse_drag;
 assert(std::abs(residual)<.0001);
 std::cout<<"PASS moving load, horizontal momentum residual "<<residual<<" kg m/s\n";
 p[lash]=deg;p[tilt]=.05;p[impulse]=.5;p[incline]=.02;
 Plant left(p);double pm[nparam];std::copy(p,p+nparam,pm);
 pm[tilt]*=-1;pm[impulse]*=-1;pm[pd]*=-1;pm[incline]*=-1;
 Plant right(pm);
 for(int i=0;i<430;i++){
    left.step(.10,3+i*.001,.001,.08);right.step(-.10,3+i*.001,.001,.08);
    assert(std::abs(left.s.th+right.s.th)<1e-10 && std::abs(left.s.x+right.s.x)<1e-10);
 }
 std::cout<<"PASS mirrored grade, input and load\n";
 Predictive test,mirror,off;
 Adaptive old;
 assert(test.predict(0,0,0,0)==0 && test.play==0);
 assert(mirror.predict(0,0,0,0)==0);
 for(int i=0;i<2400;i++){
    float th=.16f*std::sin(i*.036f), w=1.152f*std::cos(i*.036f);
    float v=1.4f*std::sin(.041f*i),x=.3f*std::sin(.02f*i);
    float u1=test.predict(th,w,v,x),u2=mirror.predict(-th,-w,-v,-x);
    assert(std::abs(u1)<=1 && std::abs(test.play)<=1 && std::isfinite(test.forecast));
    assert(std::abs(u1+u2)<.0005);
    assert(off.predict(th,w,v,x,false,false)==old.update(th,w,v,x));
 }
 std::cout<<"PASS symmetry, bounded predictions and exact baseline when both predictors disabled\n";
 Predictive pos,slow;
 pos.predict(.13f,0,1.2f,.1f);slow.predict(.13f,0,0,.1f);
 assert(pos.limit<slow.limit);
 for(int i=0;i<35;i++) pos.predict(.15f,.45f,.02f,.1f);
 assert(pos.play>.80f);
 float before=pos.play;
 pos.predict(-.15f,-.45f,-.02f,-.1f);
 assert(pos.play>=0.f && before>0.f);
 for(int i=0;i<35;i++)pos.predict(-.15f,-.45f,-.02f,-.1f);
 assert(pos.play<-.80f);
 std::cout<<"PASS reduced estimated torque at speed and finite virtual reversal time\n";
 Recovery safe,rev,monitor;
 Predictive baseline;
 assert(safe.recover(0,0,0,0)==0 && safe.margin>.9f && !safe.warning);
 rev.recover(0,0,0,0);
 for(int i=0;i<2800;++i){
    float th=.15f*std::sin(i*.036f), w=1.12f*std::cos(i*.036f);
    float v=.68f*std::sin(.041f*i),x=.19f*std::sin(.02f*i);
    float u=safe.recover(th,w,v,x), z=rev.recover(-th,-w,-v,-x);
    assert(std::abs(u)<=1 && std::abs(z+u)<.0005);
    assert(safe.pressure>=0 && safe.pressure<=1);
    assert(std::isfinite(safe.margin) && safe.authority>0 && safe.authority<=1);
    assert(std::abs(safe.margin-rev.margin)<.0005 && safe.warning==rev.warning);
    assert(monitor.recover(th,w,v,x,false)==baseline.predict(th,w,v,x));
 }
 std::cout<<"PASS bounded guard, mirrored reserve and bit-identical monitor-only commands\n";
 Recovery near,fast,opposite,shortfall;
 near.recover(.08f,0,0,0);
 fast.recover(.08f,.6f,0,0);
 opposite.recover(.08f,-.6f,0,0);
 assert(fast.margin<near.margin && opposite.margin>fast.margin);
 for(int i=0;i<16;i++) {
     shortfall.recover(.45f,3.f,1.2f,.1f);
     assert(shortfall.margin<0 && shortfall.warning==(i==15));
 }
 for(int i=0;i<150;i++)shortfall.recover(0,0,0,0);
 assert(!shortfall.warning && shortfall.margin>.15f);
 std::cout<<"PASS outward rotation reduces reserve, warning debounce and reset\n";
}
