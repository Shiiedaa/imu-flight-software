module ImuFlight {

    enum ImuState {
        OFF
        SETUP
        CALIBRATING
        RUNNING
        FAULT
    }

    enum FaultReason {
        FAILED_IN_A_ROW
        TOO_MANY_FAILED
        FROZEN
    }

    enum GyroRange {
        DEG_250
        DEG_500
        DEG_1000
        DEG_2000
    }

    enum AccelRange {
        G_2
        G_4
        G_8
        G_16
    }

    struct Vector3 {
        x: F32
        y: F32
        z: F32
    }

    port ImuSample(rotation: Vector3, acceleration: Vector3)

    active component ImuManager {

        async input port run: Svc.Sched drop

        output port i2cWrite: Drv.I2c

        output port i2cWriteRead: Drv.I2cWriteRead

        output port sampleOut: ImuSample

        async command START

        async command STOP

        event StateChanged(newState: ImuState) \
            severity activity high \
            format "IMU state changed to {}"

        event SetupFailed(status: Drv.I2cStatus) \
            severity warning high \
            format "IMU setup failed with I2C status {}"

        event WrongChipId(chipId: U8) \
            severity warning high \
            format "Wrong chip ID 0x{x}, expected 0x68"

        event ReadFailed(status: Drv.I2cStatus) \
            severity warning low \
            format "IMU read failed with I2C status {}"

        event SensorFault(reason: FaultReason) \
            severity warning high \
            format "IMU sensor fault: {}"

        event SensorRecovered \
            severity activity high \
            format "IMU sensor recovered from a fault"

        event CalibrationRestarted \
            severity warning low \
            format "IMU moved during calibration, starting again"

        event CalibrationDone(x: F32, y: F32, z: F32) \
            severity activity high \
            format "Gyro offset: {.2f}, {.2f}, {.2f} deg/s"

        event RangesApplied(gyro: GyroRange, accel: AccelRange) \
            severity activity high \
            format "IMU ranges applied: {}, {}"

        telemetry CurrentState: ImuState

        telemetry Rotation: Vector3

        telemetry Acceleration: Vector3

        time get port timeCaller

        import Fw.Command

        import Fw.Event

        import Fw.Channel

        param get port prmGetOut

        param set port prmSetOut

        param GYRO_RANGE: GyroRange default GyroRange.DEG_250

        param ACCEL_RANGE: AccelRange default AccelRange.G_2

    }
}
