// ======================================================================
// \title  AttitudeEstimator.hpp
// \author kali
// \brief  hpp file for AttitudeEstimator component implementation class
// ======================================================================

#ifndef ImuFlight_AttitudeEstimator_HPP
#define ImuFlight_AttitudeEstimator_HPP

#include "ImuFlight/Components/AttitudeEstimator/AttitudeEstimatorComponentAc.hpp"

namespace ImuFlight {

class AttitudeEstimator final : public AttitudeEstimatorComponentBase {
  public:
    // ----------------------------------------------------------------------
    // Component construction and destruction
    // ----------------------------------------------------------------------

    //! Construct AttitudeEstimator object
    AttitudeEstimator(const char* const compName  //!< The component name
    );

    //! Destroy AttitudeEstimator object
    ~AttitudeEstimator();

  private:
    // ----------------------------------------------------------------------
    // Handler implementations for typed input ports
    // ----------------------------------------------------------------------

    //! Handler implementation for sampleIn
    void sampleIn_handler(FwIndexType portNum,  //!< The port number
                          const ImuFlight::Vector3& rotation,
                          const ImuFlight::Vector3& acceleration) override;

    void checkRotation(const Vector3& rotation);

    static F32 blend(F32 gyroAngle, F32 gravityAngle);
    static F32 secondsBetween(const Fw::Time& first, const Fw::Time& second);

    static constexpr F32 RAD_TO_DEG = 57.29577951308232F;
    static constexpr F32 GYRO_WEIGHT = 0.98F;
    static constexpr F32 MAX_GAP_SECONDS = 0.5F;

    bool m_started = false;
    bool m_tooFast = false;
    F32 m_roll = 0.0F;
    F32 m_pitch = 0.0F;
    Fw::Time m_lastTime;
};

}  // namespace ImuFlight

#endif
