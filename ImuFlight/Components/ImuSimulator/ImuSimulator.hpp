// ======================================================================
// \title  ImuSimulator.hpp
// \author kali
// \brief  hpp file for ImuSimulator component implementation class
// ======================================================================

#ifndef ImuFlight_ImuSimulator_HPP
#define ImuFlight_ImuSimulator_HPP

#include "ImuFlight/Components/ImuSimulator/ImuSimulatorComponentAc.hpp"

namespace ImuFlight {

class ImuSimulator final : public ImuSimulatorComponentBase {
  public:
    // ----------------------------------------------------------------------
    // Component construction and destruction
    // ----------------------------------------------------------------------

    //! Construct ImuSimulator object
    ImuSimulator(const char* const compName  //!< The component name
    );

    //! Destroy ImuSimulator object
    ~ImuSimulator();

  private:
    // ----------------------------------------------------------------------
    // Handler implementations for typed input ports
    // ----------------------------------------------------------------------

    //! Handler implementation for read
    //!
    //! Port for guarded synchronous reading from I2C
    Drv::I2cStatus read_handler(FwIndexType portNum,   //!< The port number
                                U32 addr,              //!< I2C slave device address
                                Fw::Buffer& serBuffer  //!< Buffer with data to read/write to/from
                                ) override;

    //! Handler implementation for write
    //!
    //! Port for guarded synchronous writing to I2C
    Drv::I2cStatus write_handler(FwIndexType portNum,   //!< The port number
                                 U32 addr,              //!< I2C slave device address
                                 Fw::Buffer& serBuffer  //!< Buffer with data to read/write to/from
                                 ) override;

    //! Handler implementation for writeRead
    //!
    //! Port for synchronous writing and reading from I2C
    Drv::I2cStatus writeRead_handler(FwIndexType portNum,      //!< The port number
                                     U32 addr,                 //!< I2C slave device address
                                     Fw::Buffer& writeBuffer,  //!< Buffer to write data to the i2c device
                                     Fw::Buffer& readBuffer  //!< Buffer to read back data from the i2c device, must set
                                                             //!< size when passing in read buffer
                                     ) override;

  private:
    // ----------------------------------------------------------------------
    // Handler implementations for commands
    // ----------------------------------------------------------------------

    //! Handler implementation for command SET_CHIP_ID
    void SET_CHIP_ID_cmdHandler(FwOpcodeType opCode,  //!< The opcode
                                U32 cmdSeq,           //!< The command sequence number
                                U8 chip_id) override;

    static constexpr U32 DEVICE_ADDRESS = 0x68;  //!< The default I2C address for the MPU-6050 IMU sensor
    static constexpr U8 WHO_AM_I_REG =
        0x75;  //!< The register address for the WHO_AM_I register in the MPU-6050 IMU sensor
    static constexpr U8 DEFAULT_CHIP_ID = 0x68;  //!< The default chip ID for the MPU-6050 IMU sensor
    static constexpr U32 REGISTER_COUNT = 128;   //!< The number of registers in the MPU-6050 IMU sensor

    U8 m_registers[REGISTER_COUNT] = {};  //!< The array of registers for the simulated MPU-6050 IMU sensor
    U8 m_registerPointer =
        0;  //!< The pointer to the current register for reading/writing in the simulated MPU-6050 IMU sensor

    void SET_ROTATION_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, F32 x, F32 y, F32 z) override;
    void SET_ACCELERATION_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, F32 x, F32 y, F32 z) override;

    void updateMeasurements();
    void storeWord(U8 reg, I16 value);
    I16 toCounts(F32 value, F32 countsPerUnit);
    I32 nextNoise();
    U32 readRange(U8 reg);

    static constexpr U8 ACCEL_START_REG = 0x3B;
    static constexpr U8 GYRO_START_REG = 0x43;
    static constexpr U8 MEASUREMENT_END_REG = 0x48;
    static constexpr U8 POWER_REG = 0x6B;
    static constexpr U8 SLEEP_BIT = 0x40;
    static constexpr U32 AXIS_COUNT = 3;
    static constexpr F32 COUNTS_PER_G = 16384.0F;
    static constexpr F32 COUNTS_PER_DEG_S = 131.0F;
    static constexpr I32 NOISE_COUNTS = 8;
    static constexpr U8 GYRO_CONFIG_REG = 0x1B;
    static constexpr U8 ACCEL_CONFIG_REG = 0x1C;
    static constexpr U32 RANGE_SHIFT = 3;
    static constexpr U32 RANGE_MASK = 0x03;

    F32 m_acceleration[AXIS_COUNT] = {0.0F, 0.0F, 1.0F};
    F32 m_rotation[AXIS_COUNT] = {0.0F, 0.0F, 0.0F};
    U32 m_noiseState = 1;

    void SET_FAILURE_RATE_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, U8 percent) override;
    void FREEZE_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) override;
    void RESTORE_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) override;

    bool shouldFailRead();
    U32 nextRandom(U32& state);

    static constexpr U32 FAILURE_SEED = 2026;
    static constexpr U8 MAX_PERCENT = 100;

    U32 m_failureState = FAILURE_SEED;
    U8 m_failurePercent = 0;
    bool m_frozen = false;
};

}  // namespace ImuFlight

#endif
