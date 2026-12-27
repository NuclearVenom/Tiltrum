# Tiltrum

This is a research controller for a two-wheel, side-by-side inverted pendulum with a working sensor and motor adapter. It requires a supported, near-upright release. It cannot pick itself up. It is not certified for use around people. The Arduino examples are recorded-data bench programs. They cannot operate a motor driver.

Install the Tiltrum ZIP with the Arduino IDE's Add .ZIP Library option. The interface is C++11, using 32-bit IEEE floats, two's complement and arithmetic signed right shift.

## Commission a single value

Include Tiltrum.h and construct one tw::SingleCommission per attempt. Supply the following values at 200 Hz, in this order.

| Input | Meaning |
|---|---|
| th | Fused pitch in radians, positive forward |
| w | Gyro pitch rate in radians per second |
| v | Forward wheel travel speed in metres per second |
| x | Forward distance from this release in metres |
| z | Gyro yaw rate in radians per second |
| yaw | Right travel minus left travel divided by track width in radians |

With the robot supported, initialize the sensor origins and clear all pending motor commands. Follow the sequence below using an independent motor cutoff, a fixture and an emergency stop. Start a fresh instance if any phase fails.

1. Arm the Fit stage for 2,000 samples from a supported 3–5 degree release, unloaded on level ground. This fits only effective pitch length. The drive setting used in this stage is a single development constant, 120.
2. After WaitFront, disarm, support, reset origins and arm Front for 1,200 samples at +3.5 degrees. After WaitBack repeat with Back at −3.5 degrees.
3. For each active tick call session.tick(th,w,v,x,z,yaw,healthy). Only enable a physical drive during a valid stage. An unhealthy adapter, a timing fault or a stop request must disable hardware independently. Ending a phase returns zero. Never hold the previous command across a stage transition.
4. After Done, use tw::Length profile and session.publish(profile). Reject failure. The four raw bytes encode a single little-endian binary32 value in metres. Protect stored data with your own version, robot identifier and integrity check. A range check cannot detect every damaged or wrong-robot profile.
5. Store the value, reflash the application, and initialize a fresh tw::SingleDrive with drive.begin(profile) while disarmed. Reject false. At 200 Hz call drive.update(th,w,v,x,z,yaw). The returned left and right signals range from −1 to 1, positive forward. Apply motor polarity and safe current limits in the adapter. The response estimate starts at 44, yaw response at 62 and signed mismatch at zero. The drive response keeps adapting in RAM. Only length is learned during fitting and retained in storage.

For four fitted values use tw::Commission, tw::Profile and tw::Lite instead. Do not feed profile bytes from one format to the other. For the reference controllers use tw::Reference<tw::PID>, tw::Reference<tw::LQR> or tw::Reference<tw::RLS>. They accept the same six values through update(). Reconstruct the controller on each fresh release. None of these classes performs sensor fusion, polarity discovery, timing supervision or emergency shutdown by itself.

## Safe serial examples

Use the Commission and Balance sketches with prerecorded data only. They implement a synchronous binary test protocol at 250000 baud. There are no motor pins. Send one request, then read its entire reply before continuing. All floats use AVR little-endian binary32. Do not send line terminators.

- Commission starts in state 0. Send the ASCII byte F, + or - to arm fitting, front or back. Every reply ends with a one-byte state in the order WaitFit, Fit, WaitFront, Front, WaitBack, Back, Done, Failed (0 to 7).
- During a running stage send T followed by six floats as above. Read two floats for the wheel outputs and then the state. After state 6, send P to get four profile bytes followed by the state. Reset to start another attempt.
- Balance accepts P followed by the four profile bytes. The status byte is 1 on success. For each T request with six floats, read the two motor outputs and status. Only send T after a successful P.
- A serial timeout, bad command or invalid state can invalidate the session. The bench protocol is blocking. A real robot needs a separate nonblocking hardware integration that meets every control deadline.

The build check used Arduino AVR Boards 1.8.8, avr-g++ 7.3 and a 16 MHz ATmega328P. The serial commissioning sketch uses most of the Uno flash. Keep the two programs separate. Verify static memory, worst stack depth and loop timing after adding hardware support. A successful build and a simulated balance trial do not establish hardware safety.
