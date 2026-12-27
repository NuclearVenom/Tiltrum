#include "TwoWheelRecovery.h"
#include <cassert>
// Host-only interface and reset checks. No motor I/O.
int main() {
    TwoWheelRecovery control;
    TwoWheelMonitor monitor;
    assert(control.update(0,0,0,0)==0.f);
    for(int i=0;i<2000;i++){
        float pitch=(i%41<21?.035f:-.035f);
        float gyro=(i%27<14?.65f:-.65f);
        float v=-.21f*gyro;
        float a=control.update(pitch,gyro,v,.035f);
        float b=monitor.update(pitch,gyro,v,.035f);
        assert(control.intervention()>=0.f && control.intervention()<=1.f);
        assert(monitor.intervention()==0.f);
        assert(a>=-1.f && a<=1.f && b>=-1.f && b<=1.f);
    }
    control.reset();
    assert(control.margin()==1.f && !control.warning());
    assert(control.estimatedResponse()==44.f && control.estimatedLength()==.3f);
    assert(control.update(0,0,0,0)==0.f);
}
