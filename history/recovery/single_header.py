"""Bundle the firmware-facing controller without any simulation dependencies."""
from pathlib import Path
import re
base=''.join(re.sub(r'^#(?:pragma|include).*\n','',Path(f+'.hpp').read_text(),flags=re.M) for f in ('identify','predictive','recover'))
Path('TwoWheelRecovery.h').write_text('''#pragma once
#include <stdint.h>
#include <math.h>
// 200 Hz, stationary supported start near vertical. Provide fused IMU + encoder inputs.
// Returns a signed torque fraction. Positive torque moves the axle forward.
// The warning is advisory. Provide independent hardware protection and a cutoff.
namespace wheel_recovery_detail {
'''+base+'''
}
template<bool intervene> class TwoWheelRecoveryCore {
    wheel_recovery_detail::Recovery state;
public:
    float update(float pitch_rad, float gyro_rad_s, float speed_m_s, float position_m) {
        return state.recover(pitch_rad, gyro_rad_s, speed_m_s, position_m, intervene);
    }
    void reset(){state=wheel_recovery_detail::Recovery();}
    float estimatedLength() const {return state.length;}
    float estimatedResponse() const {return state.response;}
    float margin() const {return state.margin;} // normalized drive reserve, signed
    bool warning() const {return state.warning;} // sustained negative margin
    float intervention() const {return state.pressure;} // 0 to 1
};
typedef TwoWheelRecoveryCore<true> TwoWheelRecovery;
typedef TwoWheelRecoveryCore<false> TwoWheelMonitor;
''')
