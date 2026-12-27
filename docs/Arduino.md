# Tiltrum

This is a research controller for a two-wheel, side-by-side inverted pendulum with a working sensor and motor adapter. It requires a supported, near-upright release. It cannot pick itself up. It is not certified for use around people. The Arduino examples are recorded-data bench programs. They cannot operate a motor driver.

Install the Tiltrum ZIP with the Arduino IDE's Add .ZIP Library option. The interface is C++11, using 32-bit IEEE floats, two's complement and arithmetic signed right shift.

## Version 0.6.0 • Braking, load shifts and small sills

**Experimental, supervised use only.** In the paired motion study, the new controller stopped early in all 12 high-mounted-load trials on one tall simulated chassis. Turning off the extra tilt correction eliminated those stops but did not make the tasks pass. The new controller also recorded more early stops overall in Gazebo. Keep independent support in place. A stationary mass check does not establish safe travel under load.

The existing 200 Hz MotionDrive interface is unchanged. Reuse the same robot-specific, verified four-byte length profile. The new scheduling constants are built in. Commission and run separate firmware. For an unloaded start or normal travel, use begin, request, tick and brake as described below. No map, payload mass or new sensor is required by that path.

- Controlled braking limits the initial reference slope using calibrated length. As speed drops, the reference tapers to a minimum deceleration selected when the stop begins. The target distance accumulates only part of the braking ramp so that the robot has less distance to undo. A stopped speed reference does not imply a stationary chassis. Allow for initial forward movement, rebound, residual creep and controller delay. The command watchdog still expires after 30 ticks.
- A filtered tilt residual adds a bounded correction for changing loads. It can also respond to acceleration, grade or IMU bias. It does not identify cargo position. The previous loaded-stability verification remains a separate supervised preflight check.
- A sharp loss of wheel speed combined with a rise in pitch rate can trigger up to 35 ms of additional assistance. This response uses the remaining motor authority. It cannot guarantee that the robot will climb a step.

### Optional map cue

For a verified, straight, clear, supported test course only, call `motion.planSill(frontMetres, verified)` once after a successful begin. Supply the forward edge as an **absolute signed wheel-odometry coordinate measured from the current release origin**, in metres. A positive value below 200 is required. This is a waypoint supplied by your own application. The controller has no sensor for detecting traversable steps. The verification flag must come from independent clearance and course checks. A false return clears the cue.

The only tested crossing command peaked at 0.25 m/s. The feature can briefly raise actual speed and needs clearance beyond the obstacle. Never enable it on an unknown obstacle or near people. The aid starts within about 32 cm of the estimated edge and tapers near the lip. It times out after 8 seconds. A brake, expired request, reverse command, request above 0.30 m/s or yaw-rate request above 0.20 rad/s cancels the cue. Call `motion.cancelSill()` to clear it explicitly. Disarm or abort independently if conditions change. The recorded-data serial sketch covers the normal interface only. The AVR probe also tests a mapped crossing.

The 16 MHz application link test with a map cue and placeholder I/O used 24,008 bytes of flash and 296 bytes of static RAM. The motion object takes 221 bytes within that total. A separate instruction-level replay observed 344 bytes peak stack and a maximum of 1.856 ms per controller tick. Add and time the actual IMU, encoder, motor and application code before hardware use.

## Version 0.5.0 • Moving under balance

Use **tw::MotionDrive** in your application after supervised commissioning. A four-byte **tw::Length** remains the only fitted value needed by the motion controller. Load approval, geometry checks and driver limits remain separate responsibilities. A stationary check alone cannot qualify a robot for travel. Keep the same sensor axes, travel units, wheel radius, track width, timing, motor direction and feedback mode used in calibration.

1. Start supported and disarmed. Verify the profile belongs to this robot and check independent drive, interlock, floor and cargo limits. If loaded, require the previous mass check and separate loaded verification. Clear motor history, command queues and encoder origins. Reject failure from `motion.begin(length)`. A valid start has status Expired and zero target.
2. Use the six sensor quantities in the table below at **200 Hz**. Supply continuous, signed forward wheel distance along the path and **unwrapped** differential encoder angle, even when turning through a full circle. The gyro yaw rate is positive when the right wheel moves faster. In the trials encoder speed used a six-tick difference and pitch compensation. Confirm sensor data, interlocks, timestamps and both encoder signs independently. Never forward a stale reading as healthy.
3. Start with zero velocity and allow two seconds to settle. On each fresh command call `motion.request(metresPerSecond,radiansPerSecond)`. Refresh well inside 150 ms. Never resend an old packet as fresh. The absolute input ceilings are 0.65 m/s and 2 rad/s. These are interface bounds. The motion trials used at most 0.40 m/s and 1.40 rad/s. Commands outside the bounds or nonfinite values return false and request braking while armed. Restricted means the controller reduced a demand or clipped steering. The resulting path can differ from the request.
4. Call `auto out=motion.tick(th,w,v,x,z,yaw,healthy)` once every 5 ms. Apply normalized left and right requests only while the controller and independent interlocks are healthy. Enforce current limits, motor polarity and an external timing watchdog. Do not permit a missed deadline to leave a previous output active. The command timer counts successful calls, so it cannot detect a frozen scheduler.
5. Use `motion.brake()` for a controlled ramp to zero speed and continued balancing. If no fresh request arrives, the next tick after 30 command intervals also ramps to zero. A fresh valid request resumes motion, including after a brake. Require deliberate rearming upstream if this is undesirable. This is not an emergency stop or a guarantee of stopping distance. The robot may temporarily drive forward to regain balance.
6. On any safety fault or loss of control, independently disable drive hardware and provide mechanical support. `motion.abort()` latches Fault. `motion.disarm()` selects Off. Neither method drives pins. Active control requires a new, supported begin after either. The built-in input cutoffs are 0.52 rad pitch, 9 rad/s pitch rate, 2.5 m/s speed, 200 m signed travel, 8 rad/s yaw rate and 400 rad accumulated yaw. Avoid approaching these limits. The design has been evaluated on short journeys only.

The motion sketch is for recorded data only. It uses the serial format below at 250000 baud on a 16 MHz Uno R3. Begin from Off with L and four profile bytes. Send D with six sensor floats followed by speed and yaw-rate floats, B with six sensor floats to brake, or T with six sensor floats to advance without refreshing a command. D, B and T return left and right floats. X disarms. All replies end with a status byte in order Off 0, Tracking 1, Braking 2, Expired 3, Restricted 4 and Fault 5. The bench example blocks on the UART and omits a real-time sensor adapter. Do not attach a motor driver to it.

## Version 0.4.0 • Loaded stability and payload center of mass

This experimental check estimates **upward height above the axle and signed forward displacement from it** in the upright robot frame. It does not estimate sideways displacement or track an arbitrary trajectory. For sliding cargo the reported offset is the final settled position. Repeat the same slide during both loaded phases. The model used compact simulated payloads, with little intrinsic pitch inertia. Distributed, deformable or liquid loads can give very different results.

A successful check supports further supervised testing. Two accepted starts still crossed a physical stop in each simulator. A rejected weight or unknown condition must never be overridden to obtain a coordinate estimate. Use a rated catch fixture, independent hardware cutoff and a current limit. A zero motor command cannot catch the chassis. The replay sketch does not operate a robot.

### Run the check

Use a fresh `tw::LoadedCheck` for each proposed combination. Keep the source and integrity of your profile, mass measurements, radius, configuration and firmware under your control. A six-byte profile alone lacks the time history needed for this observer. In the separate example, the two unloaded checks must be repeated. During integrated commissioning, the observer can consume the same unloaded sensor records as the previous capacity assessment after that assessment succeeds. The simulator uses this shared history.

1. While disarmed, call `session.begin(length, caps, kind, emptyG, loadG, radiusMM, verified)`. Use a validated `tw::Length`, the paired `tw::LoadLimits`, and either `tw::Cargo::Centered` or `tw::Cargo::Shifting`. Choose Shifting for a known off-center or sliding load. Class is supplied for the existing mass check. The observer receives no mounting coordinates. Supply empty mass including wheels and battery, rounded down, and payload mass rounded up. Use an externally measured wheel radius rounded to whole millimeters. Reject false. The test range is 452–18,480 g empty, 32–115 mm wheel radius, and an additional 15–80% of the empty mass within the previous limit. Smaller loads are outside the trained measurement range.
2. Use the four stages below in order. Call `session.arm(stage, verified)` with the matching enum only when supported, oriented and ready to release. Reset sensor origins, encoder history, stale commands and motor state between phases. Begin at the indicated lean on the same clean, level reference surface. Use a full battery and verify motor, mount, traction and fixture state. Keep the robot restrained between independent releases. Install the measured cargo only after the two empty releases.
3. During each active phase call `session.tick(th,w,v,x,z,yaw,healthy)` every 5 ms. See the six input definitions below. Apply the returned left and right demands only while `session.running()` and all independent interlocks agree. Any bad sample, deadline miss, lost interlock or stop must independently remove drive power and call `session.abort()`. The adapter owns timing, IMU fusion, freshness and motor shutdown. The last tick of any stage returns zero. Disarm immediately. Failures are sticky.
4. At `tw::LoadedCheck::Disarm`, verify the motor is physically disabled, then call `session.finish(center, disarmed, verified)` once. It takes roughly 16 ms in emulation and must run outside the 200 Hz loop. Use the returned boolean and inspect `session.failure()`. False always means withhold, even when the diagnostic center is nonzero. The output `tw::Center` contains `up` and `forward` in meters and `body`, the estimated empty chassis first moment divided by total empty mass, also in meters.
5. If both this test and separate hardware checks pass, retain the original length for `tw::SingleDrive`. Recheck every change in load, mount, battery, surface or deployed software timing. Do not use any example as an unattended motor controller. The original Balance sketch and the mass-only sizing harness do not enforce loaded verification.

| Stage in tw::LoadedCheck | Lean | Samples | Stage after success |
|---|---:|---:|---|
| EmptyFront | +3.5° | 1,200 | WaitEmptyBack |
| EmptyBack | −3.5° | 1,200 | WaitLoadedFront |
| LoadedFront | +3.5° | 2,000 | WaitLoadedBack |
| LoadedBack | −3.5° | 2,000 | Disarm |

### Interpreting the decision

`Limit` covers excessive motion or an invalid reading. `ReleaseAngle` indicates initial lean outside the narrow signed window. `Baseline`, `Settling` and `Inconsistent` indicate a failed empty reference, unsettled motion or disagreement between loaded directions. `ModelRange` means the inferred values failed plausibility checks. `Lever` means the estimated payload vertical moment was too large relative to the unloaded chassis. `Offset` means excessive equilibrium lean change. The remaining errors cover configuration, order, conditions, health, mass and cancellation. There is no automatic determination of surface or motor health.

### Loaded example serial replay protocol

On a 16 MHz ATmega328P the Loaded sketch polls UART0 at 250000 baud. All integers and binary32 floats are little-endian. Reset for each new run. Send one binary request and wait for a reply. Do not add line endings. Every reply ends with one reason byte and one stage byte, in that order, following the enum order in Loaded.h. Stage 9 is Disarm, 10 Passed and 11 Failed. The boolean fields below are single bytes, 1 for true.

| Request | Reply before the two status bytes |
|---|---|
| L, 6 profile bytes, cargo byte (1 or 2), empty grams, load grams, radius mm (each uint16), verified | None |
| A, stage byte (2, 4, 6 or 8), verified | None |
| T, six float readings | Two float wheel commands |
| P, disarmed, verified | Boolean pass, then forward, up and body floats |

The serial example represents external status only for emulation. A real device needs independent sensors and a hardware disable circuit. The motion study includes an avr/serial.cjs replay client specifically for the Motion sketch.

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

Save the six data bytes or the entire seven-byte P response. The standalone calculator in the previous capacity study can read this file. The calculator performs the same integer gram conversion. It does not connect to hardware. The UART test sketch is blocking and must never be used to close a motor loop.
