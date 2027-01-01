// ======================================================================
// \title  AttitudeEstimatorTester.cpp
// \author kali
// \brief  cpp file for AttitudeEstimator component test harness implementation class
// ======================================================================

#include "AttitudeEstimatorTester.hpp"

namespace ImuFlight {

namespace {
const Vector3 STILL(0.0F, 0.0F, 0.0F);
const Vector3 FLAT(0.0F, 0.0F, 1.0F);
const Vector3 ROLLED_30(0.0F, 0.5F, 0.8660254F);
const Vector3 PITCHED_30(-0.5F, 0.0F, 0.8660254F);
}  // namespace

// ----------------------------------------------------------------------
// Construction and destruction
// ----------------------------------------------------------------------

AttitudeEstimatorTester::AttitudeEstimatorTester()
    : AttitudeEstimatorGTestBase("AttitudeEstimatorTester", AttitudeEstimatorTester::MAX_HISTORY_SIZE),
      component("AttitudeEstimator") {
    this->initComponents();
    this->connectPorts();
    this->component.loadParameters();
}

AttitudeEstimatorTester::~AttitudeEstimatorTester() {
    this->component.deinit();
}

// ----------------------------------------------------------------------
// Tests
// ----------------------------------------------------------------------

// basically just moving a fake clock forward by 100 ms each time
void AttitudeEstimatorTester::sendSample(const Vector3& rotation, const Vector3& acceleration, U32 milliseconds) {
    this->m_milliseconds += milliseconds;
    this->setTestTime(Fw::Time(this->m_milliseconds / 1000,
                               (this->m_milliseconds % 1000) * 1000));  // split total ms into (seconds, microseconds)
    this->invoke_to_sampleIn(0, rotation, acceleration);
}

// we use ASSERT_NEAR because sines square roots are never exactly perfect
void AttitudeEstimatorTester::testFirstSampleUsesGravity() {
    this->sendSample(STILL, ROLLED_30);
    ASSERT_TLM_Roll_SIZE(1);
    ASSERT_NEAR(this->tlmHistory_Roll->at(0).arg, 30.0F,
                0.01F);  // confirm the very first sample initializes straight from gravity instead of blending with 0
    ASSERT_NEAR(this->tlmHistory_Pitch->at(0).arg, 0.0F, 0.01F);
}

void AttitudeEstimatorTester::testGyroMovesAngle() {
    this->sendSample(STILL, FLAT);  // initialize at 0 deg roll and 0 deg pitch
    this->sendSample(Vector3(10.0F, -20.0F, 0.0F), FLAT);
    ASSERT_NEAR(this->tlmHistory_Roll->at(1).arg, 0.98F,
                0.001F);  // over 0.1 s, gyro moves roll to +1 deg and pitch to -2 deg, then blending with 0 deg FLAT
                          // gravity gives 0.98 * 1 = 0.98 and 0.98 * (-2) = -1.96
    ASSERT_NEAR(this->tlmHistory_Pitch->at(1).arg, -1.96F, 0.001F);
}

void AttitudeEstimatorTester::testGravityCorrectsSlowly() {
    this->sendSample(STILL, FLAT);
    this->sendSample(STILL, PITCHED_30);
    ASSERT_NEAR(this->tlmHistory_Pitch->at(1).arg, 0.6F,
                0.001F);  // gyro predicts 0 deg, so gravity pulls pitch 2% of the way to 30 deg (0.02 * 30 = 0.6)
    this->sendSample(STILL, PITCHED_30);
    ASSERT_NEAR(this->tlmHistory_Pitch->at(2).arg, 1.188F,
                0.001F);  // next step blends 0.98 * 0.6 + 0.02 * 30 = 1.188, showing each tick closes 2% of the gap

    for (U32 i = 0; i < 300; i++) {
        this->sendSample(STILL, PITCHED_30);
    }
    ASSERT_NEAR(this->tlmHistory_Pitch->at(302).arg, 30.0F,
                0.1F);  // confirm pitch settles onto 30 deg after 300 more samples while roll stays at 0
    ASSERT_NEAR(this->tlmHistory_Roll->at(302).arg, 0.0F, 0.1F);
}

void AttitudeEstimatorTester::testRotationLimit() {
    this->sendSample(Vector3(0.0F, 0.0F, 200.0F), FLAT);
    ASSERT_EVENTS_RotationTooFast_SIZE(
        0);  // confirm hitting the exact 200 deg/s limit does not warn because the check is strictly greater than

    this->sendSample(Vector3(0.0F, 0.0F, -201.0F), FLAT);
    this->sendSample(Vector3(0.0F, 210.0F, 0.0F), FLAT);
    ASSERT_EVENTS_RotationTooFast_SIZE(
        1);  // confirm -201 triggers via fabs() and staying over the limit on the next sample (210) does not log again
    ASSERT_EVENTS_RotationTooFast(0, 201.0F, 200.0F);

    this->sendSample(STILL, FLAT);
    this->sendSample(Vector3(250.0F, 0.0F, 0.0F), FLAT);
    ASSERT_EVENTS_RotationTooFast_SIZE(
        2);  // confirm dropping back to STILL re-arms the warning so 250 logs a second event

    this->sendSample(STILL, FLAT);
    this->paramSet_ROTATION_LIMIT(50.0F, Fw::ParamValid::VALID);
    this->paramSend_ROTATION_LIMIT(0, 0);
    this->sendSample(Vector3(60.0F, 0.0F, 0.0F), FLAT);
    ASSERT_EVENTS_RotationTooFast_SIZE(
        3);  // confirm updating ROTATION_LIMIT to 50 makes 60 trigger and report the new 50 limit in the event
    ASSERT_EVENTS_RotationTooFast(2, 60.0F, 50.0F);
}

void AttitudeEstimatorTester::testDriftStaysSmall() {
    this->sendSample(STILL, FLAT);
    for (U32 i = 0; i < 600; i++) {
        this->sendSample(Vector3(1.5F, 0.0F, 0.0F), FLAT);  // send 600 samples while FLAT with rotation of 1.5F
    }
    // With the gyro alone, it would be 90°. Here it stops growing where gravity pulls back as much as the error pushes,
    // even with an error this large
    ASSERT_LT(this->tlmHistory_Roll->at(599).arg, 7.5F);
    ASSERT_GT(this->tlmHistory_Roll->at(599).arg, 7.0F);
}

void AttitudeEstimatorTester::testGapRestartsFromGravity() {
    this->sendSample(STILL, FLAT);
    this->sendSample(STILL, ROLLED_30, 400);
    ASSERT_NEAR(this->tlmHistory_Roll->at(1).arg, 0.6F,
                0.001F);  // 400 ms isn't a gap yet, so roll blends 2% toward 30 deg (0.02 * 30 = 0.6)

    this->sendSample(Vector3(100.0F, 0.0F, 0.0F), ROLLED_30, 600);
    ASSERT_NEAR(
        this->tlmHistory_Roll->at(2).arg, 30.0F,
        0.01F);  // 600 ms counts as a gap, so gyro (100 deg/s) is ignored and roll restarts from gravity (30 deg)
}

}  // namespace ImuFlight
