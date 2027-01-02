// Cardinal Space Mining Club, LANCE 2027. MIT license.

// From an IMU telegram to a sample that can be relied on: when it was measured,
// without the accelerometer's offset, and level.

#pragma once

#include <optional>
#include <string>

#include "lidar/imu_sample.hpp"
#include "lidar/sick/imu/accelerometer_correction.hpp"
#include "lidar/sick/imu/imu_timing.hpp"
#include "lidar/sick/imu/orientation_correction.hpp"


namespace lance::lidar::sick
{

class ImuCorrection
{
public:
    /* A connection to a sensor begins. Of one that nobody measured, only the
     * times are corrected. */
    void begin(const std::string& serial_number);

    void setTemperature(double temperature_c);

    /* To be called for every telegram, in the order they arrive. */
    ImuSample correct(ImuReading reading, uint64_t received_ns);

protected:
    std::string serial_number;
    ImuTiming timing;
    std::optional<AccelerometerCorrection> accelerometer;
    OrientationCorrection orientation;
};

}  // namespace lance::lidar::sick
