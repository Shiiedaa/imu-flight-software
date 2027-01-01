// ======================================================================
// \title  AttitudeEstimator.cpp
// \author kali
// \brief  cpp file for AttitudeEstimator component implementation class
// ======================================================================

#include "ImuFlight/Components/AttitudeEstimator/AttitudeEstimator.hpp"
#include <algorithm>
#include <cmath>

namespace ImuFlight {

// ----------------------------------------------------------------------
// Component construction and destruction
// ----------------------------------------------------------------------

AttitudeEstimator::AttitudeEstimator(const char* const compName) : AttitudeEstimatorComponentBase(compName) {}

AttitudeEstimator::~AttitudeEstimator() {}

// ----------------------------------------------------------------------
// Handler implementations for typed input ports
// ----------------------------------------------------------------------

void AttitudeEstimator::sampleIn_handler(FwIndexType portNum, const Vector3& rotation, const Vector3& acceleration) {
    const F32 x = acceleration.get_x();
    const F32 y = acceleration.get_y();
    const F32 z = acceleration.get_z();
    const F32 gravityRoll = std::atan2(y, z) * RAD_TO_DEG;
    const F32 gravityPitch = std::atan2(-x, std::sqrt(y * y + z * z)) * RAD_TO_DEG;

    const Fw::Time now = this->getTime();
    const F32 dt = this->m_started ? secondsBetween(this->m_lastTime, now) : 0.0F;
    this->m_lastTime = now;

    // after a gap (like a fault) or at startup, the first sample starts from gravity
    if (!this->m_started || (dt > MAX_GAP_SECONDS)) {
        this->m_started = true;
        this->m_roll = gravityRoll;
        this->m_pitch = gravityPitch;

    } else {
        this->m_roll = blend(this->m_roll + rotation.get_x() * dt, gravityRoll);
        this->m_pitch = blend(this->m_pitch + rotation.get_y() * dt, gravityPitch);
    }
    this->tlmWrite_Roll(this->m_roll);
    this->tlmWrite_Pitch(this->m_pitch);
    this->checkRotation(rotation);
}

/**
 * @brief Blend gyro and accelerometer tilt angles with a complementary filter.
 *
 * A gyroscope alone fails over time because it measures spin rate rather than
 * angle: integrating tiny bias errors on each tick (angle += rate * dt) makes
 * the estimate drift without bound, even though fast turns stay smooth.
 *
 * An accelerometer alone fails during motion because it cannot separate
 * gravity from bumps, vibration, or linear pushes: gravity never drifts over
 * the long term, but single-sample tilt spikes whenever the board accelerates.
 *
 * Blending takes a weighted average whose weights sum to 1.0:
 *   GYRO_WEIGHT * gyroAngle + (1 - GYRO_WEIGHT) * gravityAngle
 * Equivalently, it starts from gyroAngle and nudges it toward gravityAngle by
 * fraction (1 - GYRO_WEIGHT) on every tick. Quick bumps barely leak through
 * the small gravity weight, while slow gyro drift is continuously pulled back
 * toward true down.
 */
F32 AttitudeEstimator::blend(F32 gyroAngle, F32 gravityAngle) {
    return GYRO_WEIGHT * gyroAngle + ((1.0F - GYRO_WEIGHT) * gravityAngle);
}

// elapsed time in seconds between two Fw::Time objects
F32 AttitudeEstimator::secondsBetween(const Fw::Time& first, const Fw::Time& second) {
    const Fw::Time gap = Fw::Time::sub(second, first);
    return static_cast<F32>(gap.getSeconds()) + static_cast<F32>(gap.getUSeconds()) / 1.0e6F;
}

// check whether any single axis (x, y, or z) of the rotation vector exceeds ROTATION_LIMIT parameter value. If so, log
// a warning event and set m_tooFast to true.
void AttitudeEstimator::checkRotation(const Vector3& rotation) {
    Fw::ParamValid valid;
    const F32 limit = this->paramGet_ROTATION_LIMIT(valid);
    const F32 fastest =
        std::max(std::fabs(rotation.get_x()), std::max(std::fabs(rotation.get_y()), std::fabs(rotation.get_z())));
    const bool tooFast = (fastest > limit);
    if (tooFast && !this->m_tooFast) {
        this->log_WARNING_HI_RotationTooFast(fastest, limit);
    }
    this->m_tooFast = tooFast;
}

}  // namespace ImuFlight
