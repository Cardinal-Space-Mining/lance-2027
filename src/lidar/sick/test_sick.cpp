// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <functional>

#include "lidar/filters/ghost_filter.hpp"
#include "lidar/sick/turns/clock_estimator.hpp"
#include "lidar/sick/driver.hpp"
#include "lidar/sick/fake_sensor.hpp"
#include "lidar/sick/turns/turn_assembler.hpp"


namespace lance::lidar::sick
{

namespace
{

using namespace std::chrono_literals;

std::vector<Segment> recordedSegments()
{
    std::vector<Segment> segments;
    for (const std::vector<uint8_t>& telegram : recordedTelegrams())
    {
        Segment segment;

        if (!isImuTelegram(telegram))
        {
            EXPECT_EQ(read(telegram, segment), "");
            segments.push_back(segment);
        }
    }

    return segments;
}

bool comesTrue(const std::function<bool()>& condition)
{
    const auto deadline = std::chrono::steady_clock::now() + 800ms;
    while (!condition() && std::chrono::steady_clock::now() < deadline)
    {
        std::this_thread::sleep_for(2ms);
    }

    return condition();
}

}  // namespace


// Five turns of the real sensor. The sums are those of the driver of lance-2026
// for the same telegrams.
TEST(SickTelegrams, GiveTheSameScansAsIn2026)
{
    TurnAssembler assembler;
    std::vector<Scan> scans;

    for (const Segment& segment : recordedSegments())
    {
        if (const auto scan = assembler.add(segment, 0))
        {
            scans.push_back(*scan);
        }

        const double since_turn_s =
            static_cast<double>(segment.index) * TURN_TIME_S / 12.;
        EXPECT_NEAR(
            beamTimeS(segment.index * SEGMENT_COLUMNS),
            since_turn_s,
            1e-4);
    }

    ASSERT_EQ(scans.size(), 5u);
    EXPECT_EQ(assembler.counts().lost_telegrams, 0u);
    EXPECT_EQ(assembler.counts().incomplete_turns, 0u);
    EXPECT_NEAR(
        static_cast<double>(scans[1].stamp_ns - scans[0].stamp_ns),
        50e6,
        0.1e6);

    uint64_t range_sum = 0;
    uint64_t intensity_sum = 0;
    size_t num_reflectors = 0;

    for (size_t beam = 0; beam < NUM_BEAMS; beam++)
    {
        range_sum += scans[0].range_mm[beam];
        intensity_sum += scans[0].intensity[beam];
        num_reflectors += scans[0].flags[beam] == FLAG_REFLECTOR;
    }

    EXPECT_EQ(range_sum, 6776469u);
    EXPECT_EQ(intensity_sum, 194067871u);
    EXPECT_EQ(num_reflectors, 0u);
}

TEST(SickTelegrams, DamagedOnesAreRefused)
{
    const std::vector<uint8_t> good = recordedTelegrams().front();
    Segment segment;
    ASSERT_EQ(read(good, segment), "");

    for (size_t i = 0; i < good.size(); i += 7)
    {
        std::vector<uint8_t> bad = good;
        bad[i] ^= 0x10;
        EXPECT_NE(read(bad, segment), "") << "byte " << i;
        EXPECT_NE(read(Bytes{good}.first(i), segment), "") << "length " << i;
    }
}

TEST(SickTurns, ALostTelegramCostsItsColumnsOnly)
{
    TurnAssembler assembler;
    std::vector<Scan> scans;

    for (const Segment& segment : recordedSegments())
    {
        const bool is_lost =
            segment.index == 3 && assembler.counts().turns == 1;
        const auto scan = is_lost ? std::nullopt : assembler.add(segment, 0);
        if (scan)
        {
            scans.push_back(*scan);
        }
    }

    ASSERT_EQ(scans.size(), 5u);
    EXPECT_EQ(assembler.counts().incomplete_turns, 1u);
    EXPECT_EQ(assembler.counts().lost_telegrams, 1u);

    const auto numReturns = [&scans](size_t scan, size_t first_column)
    {
        size_t count = 0;

        for (size_t beam = 0; beam < NUM_BEAMS; beam++)
        {
            const size_t column = beam % NUM_COLUMNS;
            count += scans[scan].range_mm[beam] > 0 &&
                     column / SEGMENT_COLUMNS == first_column / SEGMENT_COLUMNS;
        }

        return count;
    };
    EXPECT_EQ(numReturns(1, 90), 0u);
    EXPECT_GT(numReturns(1, 60), 0u);
    EXPECT_GT(numReturns(0, 90), 0u);
}

// The sensor's clock starts at 0 when it is switched on, and runs 9 ppm slow.
TEST(SickClock, FollowsDriftIgnoresDelaysAndNoticesARestart)
{
    ClockEstimator clock;
    constexpr int64_t APART_NS = 1'700'000'000'000'000'000;
    const auto hostTime = [](uint64_t sensor_us)
    {
        return static_cast<uint64_t>(
            APART_NS +
            static_cast<int64_t>(static_cast<double>(sensor_us) * 1000.009));
    };

    for (uint64_t i = 0; i < 240 * 60; i++)
    {
        const uint64_t sensor_us = i * 4167;
        const uint64_t delay_ns = i % 10 ? 300'000 + i % 7 * 50'000 : 0;
        clock.add(sensor_us, hostTime(sensor_us) + delay_ns);
    }

    const uint64_t last_us = 240 * 60 * 4167;
    const uint64_t last_ns = hostTime(last_us);
    EXPECT_NEAR(
        static_cast<double>(clock.toHostNs(last_us, last_ns) - last_ns),
        0.,
        20'000.);

    // One late telegram is no restart, five in a row are
    const uint64_t restarted_ns = last_ns + 5'000'000'000;
    for (uint64_t i = 0; i < 5; i++)
    {
        clock.add(i * 4167, restarted_ns + i * 4'167'000);
    }

    EXPECT_NEAR(
        static_cast<double>(clock.toHostNs(0, restarted_ns) - restarted_ns),
        0.,
        20'000.);
}

// The number is that of the classifier of lance-2026 for the same scans. These
// are the first 30 of its 600 trees: enough to take every kind of input.
TEST(GhostFilter, FindsTheSameGhostsAsIn2026)
{
    GhostFilter filter{
        std::string{TEST_DATA_DIR} + "/ghost_filter_30_trees.txt"};
    TurnAssembler assembler;
    std::vector<size_t> num_ghosts;

    for (const Segment& segment : recordedSegments())
    {
        if (auto scan = assembler.add(segment, 0))
        {
            filter.mark(*scan);
            num_ghosts.push_back(
                static_cast<size_t>(
                    std::ranges::count(scan->flags, FLAG_GHOST)));
        }
    }

    EXPECT_EQ(num_ghosts, (std::vector<size_t>{12, 12, 13, 14, 16}));
}

// The real sensor on 29 December 2026: tilted four ways, and lying still in
// between. After 76 s its IMU corrected its accelerometer by itself.
TEST(SickImu, LiesLevelAlthoughTheSensorSaysItLeans)
{
    struct Sample  // us, mm/s^2, 1e-4 rad/s, 0.01 C, 1e-4
    {
        uint32_t time_us;
        int16_t acceleration[3], turn_rate[3], temperature, orientation[4];
        int16_t padding;
    };
    constexpr size_t SAMPLE_BYTES = 26;

    std::ifstream file{
        std::string{TEST_DATA_DIR} + "/tilted_four_ways.imu",
        std::ios::binary};
    ImuCorrection correction;
    correction.begin("23170008");
    Eigen::Vector3d up_by_sensor{0., 0., 0.};
    Eigen::Vector3d up_by_us{0., 0., 0.};
    Eigen::Vector3d pull{0., 0., 0.};
    Sample raw{};
    size_t num_samples = 0;

    while (file.read(reinterpret_cast<char*>(&raw), SAMPLE_BYTES))
    {
        const ImuReading reading{
            .acceleration_mps2 =
                Eigen::Vector3f{
                                Eigen::Map<Eigen::Vector3<int16_t>>{raw.acceleration}
                        .cast<float>()}
                *
                1e-3f,
            .turn_rate_radps =
                Eigen::Vector3f{
                                Eigen::Map<Eigen::Vector3<int16_t>>{raw.turn_rate}
                        .cast<float>()}
                *
                1e-4f,
            .orientation =
                Eigen::Quaternionf{
                                static_cast<float>(raw.orientation[0]),
                                static_cast<float>(raw.orientation[1]),
                                static_cast<float>(raw.orientation[2]),
                                static_cast<float>(raw.orientation[3])}
                    .normalized(),
            .sensor_time_us = raw.time_us
        };
        correction.setTemperature(raw.temperature * 0.01);
        const ImuSample sample = correction.correct(
            reading,
            static_cast<uint64_t>(raw.time_us) * 1000);

        num_samples++;
        if (num_samples > 400 && num_samples <= 500)  // the first rest
        {
            const Eigen::Vector3d up = Eigen::Vector3d::UnitZ();
            up_by_sensor += reading.orientation.cast<double>().conjugate() * up;
            up_by_us += sample.orientation.conjugate() * up;
            pull += sample.acceleration_mps2;
        }
    }

    const auto angleDeg = [](const Eigen::Vector3d& a, const Eigen::Vector3d& b)
    { return std::atan2(a.cross(b).norm(), a.dot(b)) * 180. / M_PI; };
    EXPECT_GT(num_samples, 10'000u);
    EXPECT_GT(angleDeg(up_by_sensor, pull), 2.);
    EXPECT_LT(angleDeg(up_by_us, pull), 0.1);
    EXPECT_NEAR(pull.norm() / 100., 9.8, 0.03);
}

// Telegrams arrive evenly, but single ones up to 8 ms late. What the sensor
// writes into them strays by 3 ms.
TEST(SickImu, TimesFollowTheSamplesNotTheNetwork)
{
    ImuTiming timing;
    double worst_ms = 0.;

    for (int i = 0; i < 1000; i++)
    {
        const double true_ms = 9.9 * i;
        const double strayed_ms = true_ms + 5. + 1.5 * std::sin(i * 0.005);
        const double late_ms = i % 3 == 0 ? 8. : 0.;
        const uint64_t moment_ns = timing.momentNs(
            static_cast<uint64_t>(strayed_ms * 1000.),
            static_cast<uint64_t>((true_ms + 10.5 + late_ms) * 1e6));

        if (i > 25)
        {
            worst_ms = std::max(
                worst_ms,
                std::abs(static_cast<double>(moment_ns) * 1e-6 - true_ms));
        }
    }

    EXPECT_LT(worst_ms, 0.5);
}

TEST(SickSession, SetsEverythingAndSavesNothing)
{
    FakeSensor sensor;
    ColaClient client;
    Session session{client};
    std::string error;
    ASSERT_TRUE(client.connect("127.0.0.1", sensor.port, 500, error)) << error;
    ASSERT_EQ(session.start("127.0.0.1", 2115, 2116), "");

    EXPECT_EQ(session.serialNumber(), "23170008");
    EXPECT_TRUE(session.differences().empty());
    SensorHealth health;
    EXPECT_EQ(session.readHealth(health), "");
    EXPECT_NEAR(health.temperature_c, 29.05, 0.01);

    for (const std::string& command : sensor.commands())
    {
        EXPECT_EQ(command.find("mEEwriteall"), std::string::npos);
    }
}

TEST(SickSession, TellsWhichSettingsTheSensorDidNotTake)
{
    FakeSensor sensor;
    sensor.is_ignoring_filters = true;
    ColaClient client;
    Session session{client};
    std::string error;
    ASSERT_TRUE(client.connect("127.0.0.1", sensor.port, 500, error)) << error;

    EXPECT_EQ(session.start("127.0.0.1", 2115, 2116), "");
    EXPECT_EQ(session.differences().size(), 6u);  // all that begin with LFP
}

TEST(SickDriver, DeliversScansAndNoticesWhenTheSensorIsGone)
{
    FakeSensor sensor;
    std::atomic<int> num_scans{0};
    std::atomic<int> num_imu_samples{0};
    Driver driver{
        "127.0.0.1",
        [&num_scans](const Scan&) { num_scans++; },
        [&num_imu_samples](const ImuSample& sample)
        {
            num_imu_samples++;
            EXPECT_NEAR(sample.acceleration_mps2.norm(), 9.81, 1.);
                                   },
        {.commands = sensor.port, .scans = 0, .imu = 0}
    };

    EXPECT_TRUE(comesTrue(
        [&]()
        {
            return num_scans >= 5 &&
                   driver.state().phase == Driver::Phase::Streaming;
        }));
    EXPECT_GT(num_imu_samples, 0);
    EXPECT_EQ(driver.state().problem, "");

    sensor.setPower(false);
    EXPECT_TRUE(comesTrue(
        [&]() { return driver.state().phase == Driver::Phase::Failed; }));
    EXPECT_NE(driver.state().problem, "");
}

}  // namespace lance::lidar::sick
