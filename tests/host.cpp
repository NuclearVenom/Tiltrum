// Run only against synthetic numbers. No connection to motors or an IMU.
#include <Tiltrum.h>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>
int main() {
    using Motion = tw::MotionDrive;
    Motion controller;
    static_assert(sizeof(tw::Length) == 4, "The saved coefficient must be four bytes");
    assert(!controller.begin({0.f}));
    assert(controller.status() == Motion::Fault);
    assert(controller.begin({.30f}));
    assert(controller.status() == Motion::Expired);
    assert(!controller.planSill(.1f, false));
    assert(controller.request(.2f, .2f));
    for (int sample = 0; sample < 31; ++sample) {
        auto u = controller.tick(0, 0, 0, 0, 0, 0, true);
        assert(std::fabs(u.left) <= 1 && std::fabs(u.right) <= 1);
    }
    assert(controller.status() == Motion::Expired);
    assert(!controller.request(.8f, 0));
    controller.tick(0, 0, 0, 0, 0, 0, true);
    assert(controller.status() == Motion::Braking);
    auto u = controller.tick(0, 0, 0, 0, 0, 0, false);
    assert(!controller.healthy() && u.left == 0 && u.right == 0);
    assert(controller.begin({.30f}));
    controller.tick(std::numeric_limits<float>::quiet_NaN(), 0, 0, 0, 0, 0, true);
    assert(controller.status() == Motion::Fault);
    controller.disarm();
    assert(!controller.request(.1f, 0));
    std::puts("Profile, timeout, brake, input fault and disarm checks passed.");
}
