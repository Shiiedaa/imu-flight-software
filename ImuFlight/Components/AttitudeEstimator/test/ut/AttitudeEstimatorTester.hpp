// ======================================================================
// \title  AttitudeEstimatorTester.hpp
// \author kali
// \brief  hpp file for AttitudeEstimator component test harness implementation class
// ======================================================================

#ifndef ImuFlight_AttitudeEstimatorTester_HPP
#define ImuFlight_AttitudeEstimatorTester_HPP

#include "ImuFlight/Components/AttitudeEstimator/AttitudeEstimator.hpp"
#include "ImuFlight/Components/AttitudeEstimator/AttitudeEstimatorGTestBase.hpp"

namespace ImuFlight {

class AttitudeEstimatorTester final : public AttitudeEstimatorGTestBase {
  public:
    // ----------------------------------------------------------------------
    // Constants
    // ----------------------------------------------------------------------

    // Maximum size of histories storing events, telemetry, and port outputs
    static const FwSizeType MAX_HISTORY_SIZE = 1000;

    // Instance ID supplied to the component instance under test
    static const FwEnumStoreType TEST_INSTANCE_ID = 0;

  public:
    // ----------------------------------------------------------------------
    // Construction and destruction
    // ----------------------------------------------------------------------

    //! Construct object AttitudeEstimatorTester
    AttitudeEstimatorTester();

    //! Destroy object AttitudeEstimatorTester
    ~AttitudeEstimatorTester();

  public:
    // ----------------------------------------------------------------------
    // Tests
    // ----------------------------------------------------------------------

    void testFirstSampleUsesGravity();  // make sure the first sample gives the real angle at once using gravity instead
                                        // of blending with gyro
    void testGyroMovesAngle();          // make sure rotation x moves roll and rotation y moves pitch
    void testGravityCorrectsSlowly();   // make sure gravity pulls the angle by 2% per sample
    void testDriftStaysSmall();         // make sure a constant gyro error does not grow forever
    void testGapRestartsFromGravity();  // make sure the angle restarts from gravity after a gap
    void testRotationLimit();           // make sure there is one warning each time the limit is passed

  private:
    // ----------------------------------------------------------------------
    // Helper functions
    // ----------------------------------------------------------------------

    void sendSample(const Vector3& rotation, const Vector3& acceleration, U32 milliseconds = 100);

    U32 m_milliseconds = 0;  //!< simulated time in milliseconds

    //! Connect ports
    void connectPorts();

    //! Initialize components
    void initComponents();

  private:
    // ----------------------------------------------------------------------
    // Member variables
    // ----------------------------------------------------------------------

    //! The component under test
    AttitudeEstimator component;
};

}  // namespace ImuFlight

#endif
