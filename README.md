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

1. Arm the Fit stage for 2,000 samples from a supported 3–5 degree release, unloaded on level ground. This fits only effective pitch length. The initial drive setting is 120. Supervise the entire trial with enough clearance and a supported catch.
2. After WaitFront, disarm, support, reset origins and arm Front for 1,200 samples at +3.5 degrees. After WaitBack repeat with Back at −3.5 degrees.
3. For each active tick call session.tick(th,w,v,x,z,yaw,healthy). Only enable a physical drive during a valid stage. An unhealthy adapter, a timing fault or a stop request must disable hardware independently. Ending a phase returns zero. Never hold the previous command across a stage transition.
4. After Done, use tw::Length profile and session.publish(profile). Reject failure. The four raw bytes encode a single little-endian binary32 value in metres. Protect stored data with your own version, robot identifier and integrity check. A range check cannot detect every damaged or wrong-robot profile.
5. Store the value, reflash the application, and initialize a fresh tw::SingleDrive with drive.begin(profile) while disarmed. Reject false. At 200 Hz call drive.update(th,w,v,x,z,yaw). The returned left and right signals range from −1 to 1, positive forward. Apply motor polarity and safe current limits in the adapter. The response estimate starts at 44, yaw response at 62 and signed mismatch at zero. The drive response keeps adapting in RAM. Only length is learned during fitting and retained in storage.

For four fitted values use tw::Commission, tw::Profile and tw::Lite instead. Do not feed profile bytes from one format to the other. For the reference controllers use tw::Reference<tw::PID>, tw::Reference<tw::LQR> or tw::Reference<tw::RLS>. They accept the same six values through update(). Reconstruct the controller on each fresh release. None of these classes performs sensor fusion, polarity discovery, timing supervision or emergency shutdown by itself.

## What the automatic safeguard does

During the unloaded Fit stage the first sample with absolute forward odometry above 0.120 m and current fitted effective length above 0.28 m selects a fixed response setting of 8. This changes the pitch gains, increases damping and suppresses all remaining probe pulses. The estimator continues fitting length. This heuristic can also trigger on other causes of excess travel. It does not measure physical motor torque.

Use session.recoveryActive() to display the mode during fitting. Read session.recoveryUsed() before discarding the session and log it separately from the four-byte profile. If recovery was used, flag the robot for supported, incremental load testing. Neither a successful fit nor two unloaded releases demonstrate safe motion under load. The project tests found frequent falls under combinations of low grip, moving cargo and pushes. On one weak-drive Gazebo chassis, the new safeguard increased stops from 2 to 8 in 28 matched repeat starts. The initial calibration itself requires a mechanical catch. Do not run this firmware unrestrained.

Absolute measured pitch at least 0.19 rad (10.9°) or travel at least 0.45 m latches failure in Fit. Nonfinite measurements and an unhealthy adapter also force failure. Failure returns zero requests and prevents publishing or rearming. A robot without sufficient authority can still fall on zero command. Use a catch frame, current limiting, an independent watchdog and an external disable line. Clear queued motor commands. Never rely on an application loop to stop a moving chassis. The two release stages keep the existing gate in Qualify.h. The in-use controller is unchanged.

## Serial bench examples

Use the Commission and Balance sketches with prerecorded data only. They implement a synchronous binary test protocol at 250000 baud. There are no motor pins. Send one request, then read its entire reply before continuing. All floats use AVR little-endian binary32. Do not send line terminators.

- Commission starts in state 0. Send the ASCII byte F, + or - to arm fitting, front or back. Every reply ends with a one-byte state in the order WaitFit, Fit, WaitFront, Front, WaitBack, Back, Done, Failed (0 to 7).
- Send R to read one byte indicating whether recovery was used (0 or 1), followed by stage. R is available even after a failed session. During a running stage send T followed by six floats as above. Read two floats for the wheel outputs and then the state. After state 6, send P to get four profile bytes followed by the state. Reset to start another attempt.
- Balance accepts P followed by the four profile bytes. The status byte is 1 on success. For each T request with six floats, read the two motor outputs and status. Only send T after a successful P.
- A serial timeout, bad command or invalid state can invalidate the session. The commissioning sketch directly polls UART0 on a classic 16 MHz ATmega328P Uno. Keep the hardware port exclusive. The bench protocol is blocking. A real robot needs a separate nonblocking hardware integration that meets every control deadline.

The build check used Arduino AVR Boards 1.8.8, avr-g++ 7.3 and a 16 MHz ATmega328P. The serial commissioning sketch uses most of the Uno flash. Keep the two programs separate. Verify static memory, worst stack depth and loop timing after adding hardware support. A successful build and a simulated balance trial do not establish hardware safety.

## After calibration · capacity estimate (version 0.3.0)

This optional assessment is an experimental screen for supervised load trials. One measured empty weight including wheels, batteries, sensors and the normal frame gives the scale in grams. The controller cannot infer absolute mass, the true center of gravity, grip or a safe working load from a tilt signal alone. The user or an external sensor must also provide the proposed payload weight and class for the preflight check.

There are two workflows.

1. If you already have a valid four-byte profile from the same unchanged chassis, transfer it into the Capacity stage. This requires two fresh supervised releases, 6 s per direction. Previously stored length alone lacks the response measurements needed by the estimator.
2. For a new installation, run the original guarded SingleFit under supervision for 2,000 samples at 200 Hz. A tripped fit must immediately disarm. Only the Ready status from finish() may supply a length candidate. In a separate disarmed step, run CapacityCheck for the two signed validations in place of the old two release checks. This is the sequence used by the experiment. Never use unvalidated candidate bytes for deployment.

Use the separate stages to fit classic Uno memory. The tested examples have no motor or IMU pins. For hardware work, integrate a real-time sensor adapter, independent timing watchdog, physical catch, current and travel limits, and an external enable line. A request of zero cannot catch a falling body. Keep people clear. Assess only the same hardware, software timing, battery and mount configuration that was tested.

### C++ interface

- Create one tw::CapacityCheck named check. While disarmed call check.begin(length) with a matching tw::Length. Reject false.
- Use a supported, unloaded start on level ground. Reset all origins, stale commands and driver history. Arm check.arm(tw::CapacityCheck::Front) from +3.5° and call check.tick(th,w,v,x,z,yaw,healthy) every 5 ms with the six inputs documented above. Only request torque when check.running() is true and independent interlocks agree. Disarm on every transition. After WaitBack, support the robot, reset origins and motor history, then repeat with Back at −3.5°. Neither hand may restrain the normal motion being measured. Any missed tick or sensor fault must cut drive power independently. The software abort is sticky.
- After Done, while disarmed, call check.publish(length,limits) with tw::Length and tw::LoadLimits. Failure clears both outputs. A zero in a limit slot means withhold every positive payload for that class. There is no certification for unloaded operation. No model inference runs in the deployed pitch loop.
- limits.centered and limits.shifting are percentages of empty mass. With tw::Cargo::Centered or tw::Cargo::Shifting, call limits.grams(kind,emptyG) to get a rounded-down gram limit. The supported empty-weight input is 452–18,480 g. A zero result means withhold. Round the measured empty weight down and requested load up, allowing for scale errors. Use the lower of this estimate and all independent mechanical, electrical, thermal and application limits.
- For an estimated preflight decision, use limits.allows(kind,emptyG,payloadG,conditionsVerified). If only a mass fraction is known, use limits.allowsFraction(kind,requestBasisPoints,conditionsVerified), where 2,000 means 20%. Unknown type, zero request, out-of-range weight, invalid limits, unverified conditions or an oversized request yields false. Never convert a missing reading to an authorization. There is no automatic input for battery or floor conditions. Reassess before every change in payload. A false result means do not release. A true result only permits further fixture testing.
- Store the 4-byte length followed by two one-byte percentages, centered then shifting. Only length is a fitted feedback coefficient. Validate record version, robot identity and integrity separately. A valid-looking stale record can be unsafe. Load only the original length into tw::SingleDrive. The sidecar limits are for supervised preflight. The basic Balance example has no payload gate. See avr/load_controller.cpp in the experiment for the size-test integration.

### Supported conditions and failure modes

The simulations covered fixed centered loads at 0.55 and 1.85 times bare-body center height, and off-center or sliding loads at 1.18 times that height with fore-aft offset 0.14–0.30 times it. These are modeled layouts, not a proof between layouts. Use the shifting class for any eligible offset or mobile load. If unable to verify the mounting assumptions, set conditionsVerified to false. Lateral imbalance, sloshing fluids, passengers, new attachments, severe pushes, worn gears, icy floors and lost motor torque are outside the validated use. The normal simulations included up to ±1.5° slope, nominal drive voltage fraction 0.82–0.99 and a range of floor friction, motor lags and backlash. Use the separate report for the observed failure rates, including failures below the proposed limit. Begin any supported hardware validation unloaded, then increase slowly and stop at the first sign of instability.

### Capacity serial bench

On a classic 16 MHz ATmega328P, the Capacity example directly polls UART0 at 250000 baud. Send one binary request at a time. No line endings. Replies end with a one-byte stage, numbered Idle 0, WaitFront 1, Front 2, WaitBack 3, Back 4, Done 5, Failed 6. Reset to start a new session.

| Request | Response before stage |
|---|---|
| L and the four little-endian length bytes | None |
| + or - | None |
| T and six little-endian binary32 sensor readings | Two float wheel commands |
| P after Done | Length bytes and the two percentage bytes |
| G after Done and an unsigned little-endian 16-bit empty weight in grams | Two unsigned little-endian 16-bit gram limits |

Save the six data bytes or the entire seven-byte P response. Open calculator.html locally and load the file. The calculator performs the same integer gram conversion. It does not connect to hardware. The UART test sketch is blocking and must never be used to close a motor loop.
