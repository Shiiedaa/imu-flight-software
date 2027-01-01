module ImuFlight {
    @ Estimates roll and pitch from each IMU sample
    passive component AttitudeEstimator {

        sync input port sampleIn: ImuSample

        event RotationTooFast(rotation: F32, limit: F32) \
            severity warning high \
            format "Rotation of {.1f} deg/s is above the limit of {.1f} deg/s"

        telemetry Roll: F32 format "{.1f} deg"

        telemetry Pitch: F32 format "{.1f} deg"

        param ROTATION_LIMIT: F32 default 200.0

        time get port timeCaller

        import Fw.Command

        import Fw.Event

        import Fw.Channel

        param get port prmGetOut

        param set port prmSetOut

    }
}
