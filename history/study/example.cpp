// A minimal compile check, without peripherals or safety interlocks.
#include "identify.hpp"
#include <assert.h>
int main() {
    Adaptive controller;
    for (int i=0;i<1000;++i)
        assert(controller.update(0.f,0.f,0.f,0.f)==0.f);
    assert(controller.updates==0);
    for (int i=0;i<2000;++i) {
        float command=controller.update((i%30<15?.04f:-.04f), (i%40<20?.2f:-.2f),
                                        (i%40<20?-.08f:.08f),.02f);
        assert(command>=-1.f && command<=1.f);
    }
    assert(controller.updates>0);
}
