// ======================================================================
// \title  ImuManager.hpp
// \author kali
// \brief  hpp file for ImuManager component implementation class
// ======================================================================

#ifndef ImuFlight_ImuManager_HPP
#define ImuFlight_ImuManager_HPP

#include <bitset>
#include "ImuFlight/Components/ImuManager/ImuManagerComponentAc.hpp"

namespace ImuFlight {

class ImuManager final : public ImuManagerComponentBase {
  public:
    // ----------------------------------------------------------------------
    // Component construction and destruction
    // ----------------------------------------------------------------------

    //! Construct ImuManager object
    ImuManager(const char* const compName  //!< The component name
    );

    //! Destroy ImuManager object
    ~ImuManager();

  private:
    // ----------------------------------------------------------------------
    // Handler implementations for typed input ports
    // ----------------------------------------------------------------------

    //! Handler implementation for run
    void run_handler(FwIndexType portNum,  //!< The port number
                     U32 context           //!< The call order
                     ) override;

  private:
    // ----------------------------------------------------------------------
    // Handler implementations for commands
    // ----------------------------------------------------------------------

    //! Handler implementation for command START
    void START_cmdHandler(FwOpcodeType opCode,  //!< The opcode
                          U32 cmdSeq            //!< The command sequence number
                          ) override;

    //! Handler implementation for command STOP
    void STOP_cmdHandler(FwOpcodeType opCode,  //!< The opcode
                         U32 cmdSeq            //!< The command sequence number
                         ) override;

    void changeState(ImuState::T newState);
    void setUpSensor();
    void readSensor();
    void recordRead(Drv::I2cStatus status);
    void enterFault(FaultReason::T reason);
    void clearFailures();
    void retrySetup();
    void startCalibration();
    void calibrate();
    bool isFrozen(const U8* sample);
    bool readSample(U8* bytes);

    Drv::I2cStatus writeRegister(U8 reg, U8 value);
    Drv::I2cStatus readRegisters(U8 startReg, U8* bytes, U32 count);
    Drv::I2cStatus applyRanges();

    static Vector3 toVector(const U8* bytes, F32 countsPerUnit);
    static Vector3 add(const Vector3& a, const Vector3& b);
    static Vector3 subtract(const Vector3& a, const Vector3& b);
    static bool isLarge(const Vector3& change);

    static constexpr U32 DEVICE_ADDRESS = 0x68;
    static constexpr U8 WHO_AM_I_REG = 0x75;
    static constexpr U8 EXPECTED_CHIP_ID = 0x68;
    static constexpr U8 POWER_REG = 0x6B;
    static constexpr U8 WAKE_VALUE = 0x00;
    static constexpr U8 SLEEP_VALUE = 0x40;
    static constexpr U8 MEASUREMENT_START_REG = 0x3B;
    static constexpr U32 MEASUREMENT_SIZE = 14;
    static constexpr U32 GYRO_OFFSET = 8;
    static constexpr U32 ACCEL_OFFSET = 0;
    static constexpr F32 COUNTS_PER_G = 16384.0F;
    static constexpr F32 COUNTS_PER_DEG_S = 131.0F;
    static constexpr U32 READ_WINDOW = 50;
    static constexpr U32 MAX_FAILED_IN_WINDOW = 10;
    static constexpr U32 MAX_FAILED_IN_A_ROW = 5;
    static constexpr U32 RETRY_TICKS = 10;  // 100ms * 10 ticks = 1 second between each retry tick
    static constexpr U32 MAX_IDENTICAL_SAMPLES = 20;
    static constexpr U32 CALIBRATION_SAMPLES = 50;
    static constexpr F32 MAX_CALIBRATION_CHANGE = 5.0F;
    static constexpr U8 GYRO_CONFIG_REG = 0x1B;
    static constexpr U8 ACCEL_CONFIG_REG = 0x1C;
    static constexpr U32 RANGE_SHIFT = 3;

    U32 m_failedInARow = 0;
    U32 m_ticksInFault = 0;
    U32 m_identicalSamples = 0;
    U32 m_calibrationCount = 0;
    U8 m_lastSample[MEASUREMENT_SIZE] = {};
    F32 m_countsPerDegS = COUNTS_PER_DEG_S;
    F32 m_countsPerG = COUNTS_PER_G;
    bool m_recovering = false;  // this lets us know if we are recovering or doing a normal start (both end in RUNNING
                                // so we need to know where it started)
    bool m_calibrated = false;
    std::bitset<READ_WINDOW> m_recentFailures;  // row of 50 bits to read the last 50 readings of the sensor
    ImuState::T m_state = ImuState::OFF;

    Vector3 m_firstRotation;
    Vector3 m_rotationSum;
    Vector3 m_gyroOffset;
};

}  // namespace ImuFlight

#endif
