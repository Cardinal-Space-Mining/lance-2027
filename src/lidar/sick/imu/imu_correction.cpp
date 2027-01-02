// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "lidar/sick/imu/imu_correction.hpp"

#include "common/log.hpp"


namespace lance::lidar::sick
{

void ImuCorrection::begin(const std::string& serial_number)
{
    this->timing.reset();

    if (serial_number == this->serial_number)
    {
        return;
    }

    this->serial_number = serial_number;
    this->orientation = {};
    this->accelerometer.reset();

    const auto calibration = findCalibration(serial_number);
    if (calibration)
    {
        this->accelerometer.emplace(*calibration);
        return;
    }

    LOG_WARN(
        "lidar",
        "nobody has measured the accelerometer of sensor {}: level may be up "
        "to 5 degrees off",
        serial_number);
}

void ImuCorrection::setTemperature(double temperature_c)
{
    if (this->accelerometer)
    {
        this->accelerometer->setTemperature(temperature_c);
    }
}

ImuSample ImuCorrection::correct(ImuReading reading, uint64_t received_ns)
{
    if (this->accelerometer && this->accelerometer->correct(reading))
    {
        LOG_INFO(
            "lidar",
            "the IMU has {} its accelerometer by itself",
            this->accelerometer->state() ==
                    AccelerometerCorrection::ImuState::SelfCorrected
                ? "corrected"
                : "not corrected");
    }
    if (this->accelerometer && this->accelerometer->hasTemperature())
    {
        this->orientation.correct(reading, this->accelerometer->gyroOffset());
    }

    return {
        .stamp_ns = static_cast<int64_t>(
            this->timing.momentNs(reading.sensor_time_us, received_ns)),
        .acceleration_mps2 = reading.acceleration_mps2.cast<double>(),
        .turn_rate_radps = reading.turn_rate_radps.cast<double>(),
        .orientation = reading.orientation.cast<double>()};
}

}  // namespace lance::lidar::sick
