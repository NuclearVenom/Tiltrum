"""Bundle the firmware-facing controller without a simulation dependency."""
from pathlib import Path
base=Path('identify.hpp').read_text().replace('#pragma once','').replace('#include <stdint.h>','')
pred=Path('predictive.hpp').read_text().replace('#pragma once','').replace('#include "identify.hpp"','')
Path('TwoWheelPredictive.h').write_text('''#pragma once
#include <stdint.h>
// Portable C++11 inner controller. 200 Hz only. No sensors or motor drivers.
// A new instance assumes a stationary, supported start near upright.
// update returns signed torque fraction. Positive drive moves the axle forward.
namespace wheel_balance_detail {
'''+base+pred+'''
}
template<bool compensateBacklash> class TwoWheelCore {
    wheel_balance_detail::Predictive state;
public:
    float update(float pitch_rad, float gyro_rad_s, float speed_m_s, float position_m) {
        return state.predict(pitch_rad,gyro_rad_s,speed_m_s,position_m,true,compensateBacklash);
    }
    void reset(){state=wheel_balance_detail::Predictive();}
    float estimatedLength() const {return state.length;}
    float estimatedResponse() const {return state.response;}
};
typedef TwoWheelCore<true> TwoWheelPredictive;
typedef TwoWheelCore<false> TwoWheelSaturationOnly;
''')
