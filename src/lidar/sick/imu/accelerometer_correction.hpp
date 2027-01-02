// Cardinal Space Mining Club, LANCE 2027. MIT license.

/*  Takes the offset out of the IMU's accelerometer.
 *
 *  The multiScan's accelerometer reads up to 0.95 m/s^2 too much, which looks
 *  like 3 to 5 deg of tilt. Measured on one sensor (csm-dev,
 *  notebook/2026-12-lidar-imu):
 *  - The offset depends on the temperature inside the sensor, by about
 *    0.1 deg of tilt per degree C, and comes back the same way on cooling.
 *  - The IMU sometimes corrects itself: after it was tilted a few times and
 *    lay still in between, it takes out the offset of that moment in one
 *    step. The error it then has still changes with the temperature.
 *  - Switching it off undoes that. Nothing the sensor sends says which state
 *    it is in.
 *  - Each axis also has a scale error of up to 0.8 %, in both states.
 *
 *  So the state has to be watched, or the offset is taken out twice. Whenever
 *  the sensor is at rest, two things are looked at:
 *  - Did up jump? The gyro carries the last up over to this rest. If the IMU
 *    corrected itself in between, the acceleration has moved against it by
 *    just the known offset. That shows the change at once, but not the state:
 *    if the state is wrong, the carried up is wrong in the same way.
 *  - How long is it? At rest the true acceleration is 9.8 m/s^2 long. This
 *    shows the state itself, also when the driver starts later than the
 *    sensor, and puts a wrong one right. But the way LANCE-2 carries the
 *    sensor the two states differ by only 0.07 (warm) to 0.17 m/s^2 (cold),
 *    so it is collected over a few seconds.
 *
 *  The orientation in the IMU's telegrams leans by the same offset.
 *  orientation_correction.hpp puts that right, with what comes out here.
 */
#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include <Eigen/Core>

#include "lidar/sick/turns/telegram.hpp"


namespace lance::lidar::sick
{

/* What one sensor reads: scale * true acceleration + offset, for each of its
 * axes. The offset is a parabola over the internal temperature, around
 * temperature_c. */
struct AccelerometerCalibration
{
public:
    Eigen::Vector3d scale{1., 1., 1.};
    double temperature_c{0.};
    Eigen::Vector3d offset{0., 0., 0.};              // m/s^2, at temperature_c
    Eigen::Vector3d per_degree{0., 0., 0.};          // m/s^2 per C
    Eigen::Vector3d per_degree_squared{0., 0., 0.};  // m/s^2 per C^2

public:
    Eigen::Vector3d offsetAt(double temperature_c) const;
};


/* Of a sensor that was measured, by its serial number. Otherwise nullopt. */
std::optional<AccelerometerCalibration> findCalibration(
    const std::string& serial_number);


/* Feed it every IMU sample in order. Not thread-safe: the receive thread
 * owns it. */
class AccelerometerCorrection
{
public:
    enum class ImuState
    {
        Raw,            // reads its offset, as after switching on
        SelfCorrected,  // took the offset out by itself
    };

    /* What the state is based on. */
    enum class Basis
    {
        Assumed,     // the default (Raw), nothing seen yet that tells
        SwitchedOn,  // samples from right after the sensor's start
        Measured,    // at rest, from the jump or the length
    };

public:
    explicit AccelerometerCorrection(
        const AccelerometerCalibration& calibration);

public:
    /* The sensor's internal temperature. Until the first one, samples are
     * left as they are. */
    void setTemperature(double temperature_c);

    /* Watches the sample, then replaces its acceleration by the true one.
     * Returns true if the state changed with this sample. */
    bool correct(ImuReading& reading);

public:
    ImuState state() const { return this->imu_state; }
    Basis basis() const { return this->state_basis; }
    bool hasTemperature() const { return this->temperature_c.has_value(); }
    /* What is being taken out now (m/s^2). */
    Eigen::Vector3d offset() const;
    /* What the gyro reads at rest (rad/s). Zero until the first rest. */
    const Eigen::Vector3d& gyroOffset() const { return this->gyro_offset; }

protected:
    /* Sums over a block of samples. */
    struct Block
    {
        uint32_t num_samples{0};
        Eigen::Vector3d acceleration{0., 0., 0.};
        Eigen::Vector3d acceleration_squared{0., 0., 0.};
        Eigen::Vector3d angular_velocity{0., 0., 0.};
    };

    /* What a block at rest measured. */
    struct Rest
    {
        Eigen::Vector3d acceleration{0., 0., 0.};      // m/s^2, mean
        Eigen::Vector3d angular_velocity{0., 0., 0.};  // rad/s, mean
        double sigma{0.};  // of the mean acceleration, m/s^2
    };

protected:
    void startOver(uint64_t time_us);
    void forgetReference();
    void carryReference(
        const Eigen::Vector3d& angular_velocity,
        double seconds);
    void addToBlock(
        const Eigen::Vector3d& acceleration,
        const Eigen::Vector3d& angular_velocity);
    /* The block's means, unless the sensor moved or shook too much. */
    static std::optional<Rest> restIn(const Block& block);
    /* A full block. Returns true if the state changed. */
    bool finishBlock();
    bool watchState(const Rest& rest);
    /* Log-likelihood ratios: of Raw against SelfCorrected, and of the IMU
     * having corrected itself since the reference against not. */
    double evidenceOfRaw(const Rest& rest) const;
    double evidenceOfJump(const Rest& rest) const;
    /* The offset the IMU would have in that state now. */
    Eigen::Vector3d offsetIn(ImuState state) const;
    /* The true acceleration, if the IMU is in that state. */
    Eigen::Vector3d trueAcceleration(
        const Eigen::Vector3d& reading,
        ImuState state) const;
    void enterState(ImuState state);
    void updateReference(const Eigen::Vector3d& acceleration);

protected:
    AccelerometerCalibration calibration;
    std::optional<double> temperature_c;

    // --- State ---------------------------------------------------------------
    ImuState imu_state{ImuState::Raw};
    Basis state_basis{Basis::Assumed};
    /* When the IMU corrected itself, if it was known to be raw before: from
     * then on only the change since that temperature is left. */
    std::optional<double> self_correction_temperature_c;
    /* What the length has said so far: > 0 for Raw. Limited, so that it can
     * change its mind. */
    double collected_evidence{0.};

    // --- Time ----------------------------------------------------------------
    bool has_sample{false};
    uint64_t last_time_us{0};  // sensor clock

    // --- Reference: up at the last rest, carried along by the gyro -----------
    bool has_reference{false};
    Eigen::Vector3d reference_up{0., 0., 0.};  // unit length, sensor axes
    double reference_age_s{0.};
    double reference_turned_rad{0.};  // all turning since, not the net angle
    Eigen::Vector3d gyro_offset{
        0.,
        0.,
        0.};  // rad/s, its mean at the last rests

    Block block;
    std::optional<Rest> previous_rest;  // of the block before, if it was one
};

}  // namespace lance::lidar::sick
