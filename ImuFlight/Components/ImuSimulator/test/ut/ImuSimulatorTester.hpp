// ======================================================================
// \title  ImuSimulatorTester.hpp
// \author kali
// \brief  hpp file for ImuSimulator component test harness implementation class
// ======================================================================

#ifndef ImuFlight_ImuSimulatorTester_HPP
#define ImuFlight_ImuSimulatorTester_HPP

#include "ImuFlight/Components/ImuSimulator/ImuSimulator.hpp"
#include "ImuFlight/Components/ImuSimulator/ImuSimulatorGTestBase.hpp"

namespace ImuFlight {

class ImuSimulatorTester final : public ImuSimulatorGTestBase {
  public:
    // ----------------------------------------------------------------------
    // Constants
    // ----------------------------------------------------------------------

    // Maximum size of histories storing events, telemetry, and port outputs
    static const FwSizeType MAX_HISTORY_SIZE = 10;

    // Instance ID supplied to the component instance under test
    static const FwEnumStoreType TEST_INSTANCE_ID = 0;

  public:
    // ----------------------------------------------------------------------
    // Construction and destruction
    // ----------------------------------------------------------------------

    //! Construct object ImuSimulatorTester
    ImuSimulatorTester();

    //! Destroy object ImuSimulatorTester
    ~ImuSimulatorTester();

  public:
    // ----------------------------------------------------------------------
    // Tests
    // ----------------------------------------------------------------------

    void testChipId();         // make sure we can read the ID, change it and read the new one
    void testWriteThenRead();  // make sure the value we write to a box comes back
    void testWrongAddress();   // make sure another address except the one specified gets an error
    void testEmptyWrite();     // make sure that a 0-byte write is rejected as it is empty
    void testMotion();         // make sure the motion we set is the same motion we read
    void testAcceleration();   // make sure that updating acceleration to an awake chip updates the three accelerometer
                               // output registers
    void testNoise();          // make sure two readings in a row are never identical
    void testAsleep();         // make sure a sleeping chip always returns 0
    void testFailureRate();    // make sure a failure rate is updated and changes how often I2C reads fail
    void testFailureRateLimit();  // make sure the failure limit set cannot pass 100%
    void testFreeze();            // make sure a frozen chip does not update values
    void testRestore();           // make sure that restore clears the freeze, the failure rate and the wrong chip ID
    void testRanges();            // make sure the range registers change the scale of the measurements

    void writeRegister(U8 reg, U8 value);

  private:
    // ----------------------------------------------------------------------
    // Helper functions
    // ----------------------------------------------------------------------

    void wakeChip();
    void readWords(U8 startReg, I16* words, U32 count);
    U32 countFailedReads(U32 reads);

    //! Connect ports
    void connectPorts();

    //! Initialize components
    void initComponents();

  private:
    // ----------------------------------------------------------------------
    // Member variables
    // ----------------------------------------------------------------------

    //! The component under test
    ImuSimulator component;
};

}  // namespace ImuFlight

#endif
