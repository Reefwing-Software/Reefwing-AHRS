// Copyright (c) 2026 David Such
//
// This software is released under the MIT License.
// https://opensource.org/licenses/MIT

/*****************************************************************************************
  Reefwing-AHRS Madgwick Regression Test (synthetic data)

  Purpose
  - Drive ReefwingAHRS::madgwickUpdate() with synthetic IMU data (no hardware IMU).
  - Guards against the bug fixed in 2.4.3: when the sensor readings exactly match the
    current attitude, the gradient descent correction is zero. The filter divided by
    its magnitude anyway, which turned the quaternion into NaN (even with beta = 0).

  Test cases (each starts from a reset, identity attitude)
  1. Zero gyro, accel (0,0,1), mag (1,0,0), default beta -> quaternion stays (1,0,0,0)
  2. Same inputs with beta = 0                            -> quaternion stays (1,0,0,0)
  3. Zero gyro, accel (0,0,1), no magnetometer (zeros)    -> quaternion stays (1,0,0,0)
  4. Matched sensors, gyro 1 rad/s about X, beta = 0, one 10 ms update
                                                          -> gyro is still integrated,
                                                             q1 = 0.005, unit length
  5. Accelerometer rolled 30 degrees, 10 s of updates     -> roll converges to 30 degrees
     (checks the correction still works when it is not zero)

  Key details
  - madgwickUpdate() takes gyro rates in *radians per second*. ReefwingAHRS::update()
    converts from degrees per second before calling it.
  - Accel and mag inputs are normalised inside the filter, so any consistent units work.

  Wiring
  - None. This sketch does not call ahrs.begin() and does not touch I2C.

  Output
  - Serial @ 115200. One PASS/FAIL line per case plus a summary.

******************************************************************************************/

#include <Arduino.h>
#include <ReefwingAHRS.h>

// ---------------------------- Configuration ----------------------------

static constexpr float DT        = 0.01f;   // 10 ms - a typical 100 Hz IMU update rate
static constexpr float BETA      = 0.6f;    // Madgwick gain used for the tests
static constexpr float Q_TOL     = 1e-4f;   // Tolerance on quaternion components
static constexpr float ROLL_TOL  = 1.0f;    // Tolerance on converged roll (degrees)

ReefwingAHRS ahrs;
int failures = 0;

// -------------------------------- Helpers --------------------------------

// True if x is neither NaN nor infinite. (x - x) is NaN for both, and NaN != 0.
// Written this way because isfinite()/isnan() are not portable across Arduino cores.
bool isFiniteNumber(float x) { return (x - x) == 0.0f; }

bool quaternionIsFinite(const Quaternion &q) {
  return isFiniteNumber(q.q0) && isFiniteNumber(q.q1) && isFiniteNumber(q.q2) && isFiniteNumber(q.q3);
}

bool quaternionNear(const Quaternion &q, float e0, float e1, float e2, float e3) {
  return quaternionIsFinite(q) &&
         fabs(q.q0 - e0) < Q_TOL && fabs(q.q1 - e1) < Q_TOL &&
         fabs(q.q2 - e2) < Q_TOL && fabs(q.q3 - e3) < Q_TOL;
}

// Put the AHRS back to the identity attitude with the given Madgwick gain.
void resetIdentity(float beta) {
  ahrs.reset();
  ahrs.setFusionAlgorithm(SensorFusion::MADGWICK);
  ahrs.setBeta(beta);
}

// Run the Madgwick filter for a number of fixed-size steps with constant sensor data.
void run(const SensorData &d, int steps) {
  for (int i = 0; i < steps; i++) {
    ahrs.madgwickUpdate(d, DT);
  }
}

void report(const char *name, bool ok) {
  const Quaternion q = ahrs.getQuaternion();

  Serial.print(ok ? "PASS  " : "FAIL  ");
  Serial.print(name);
  Serial.print(": q = (");
  Serial.print(q.q0, 5); Serial.print(", ");
  Serial.print(q.q1, 5); Serial.print(", ");
  Serial.print(q.q2, 5); Serial.print(", ");
  Serial.print(q.q3, 5); Serial.println(")");

  if (!ok) { failures++; }
}

// ---------------------------------- Main ----------------------------------

void setup() {
  Serial.begin(115200);
  while (!Serial) { /* wait on boards that need it */ }

  Serial.println(F("Reefwing AHRS - Madgwick Regression Test\n"));

  // 1. Sensors exactly match the identity attitude: correction is zero.
  {
    SensorData d{};
    d.az = 1.0f;   // gravity straight down
    d.mx = 1.0f;   // magnetic field along X
    resetIdentity(BETA);
    run(d, 100);
    report("matched sensors, default beta", quaternionNear(ahrs.getQuaternion(), 1.0f, 0.0f, 0.0f, 0.0f));
  }

  // 2. The same with beta = 0 (the NaN used to appear even with no correction gain).
  {
    SensorData d{};
    d.az = 1.0f;
    d.mx = 1.0f;
    resetIdentity(0.0f);
    run(d, 100);
    report("matched sensors, beta = 0    ", quaternionNear(ahrs.getQuaternion(), 1.0f, 0.0f, 0.0f, 0.0f));
  }

  // 3. No magnetometer data (a 6 DOF IMU), level and still.
  {
    SensorData d{};
    d.az = 1.0f;
    resetIdentity(BETA);
    run(d, 100);
    report("level, no magnetometer       ", quaternionNear(ahrs.getQuaternion(), 1.0f, 0.0f, 0.0f, 0.0f));
  }

  // 4. Zero correction must not stop the gyro being integrated.
  //    One step at 1 rad/s about X: q1 = 0.5 * rate * DT = 0.005, then normalised.
  {
    SensorData d{};
    d.az = 1.0f;
    d.mx = 1.0f;
    d.gx = 1.0f;   // rad/s
    resetIdentity(0.0f);
    run(d, 1);
    report("gyro integrated, zero correction", quaternionNear(ahrs.getQuaternion(), 0.99999f, 0.005f, 0.0f, 0.0f));
  }

  // 5. A non-zero correction still works: the filter follows the accelerometer.
  {
    const float tilt = 30.0f * DEG_TO_RAD;
    SensorData d{};
    d.ay = sin(tilt);
    d.az = cos(tilt);
    resetIdentity(BETA);
    run(d, 1000);

    Quaternion q = ahrs.getQuaternion();
    const float rollDeg = q.toEulerAngles(0.0f).roll;
    const bool ok = quaternionIsFinite(q) && fabs(rollDeg - 30.0f) < ROLL_TOL;

    report("converges to 30 deg roll     ", ok);
    Serial.print(F("      roll = ")); Serial.print(rollDeg, 2); Serial.println(F(" deg (expected 30.00)"));
  }

  Serial.println();
  if (failures == 0) {
    Serial.println(F("ALL TESTS PASSED"));
  } else {
    Serial.print(failures); Serial.println(F(" TEST(S) FAILED"));
  }
  Serial.println(F("TEST CONCLUDED"));
}

void loop() { }
