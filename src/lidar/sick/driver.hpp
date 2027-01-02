// Cardinal Space Mining Club, LANCE 2027. MIT license.

// The multiScan136, from its address to scans and IMU samples.
//
// Runs on a thread of its own, which connects, starts the sensor, receives, and
// begins again whenever that ends: sensor off, cable out, started later than us.

#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>

#include "lidar/imu_sample.hpp"
#include "lidar/scan.hpp"
#include "lidar/sick/turns/clock_estimator.hpp"
#include "lidar/sick/connection/cola_client.hpp"
#include "lidar/sick/imu/imu_correction.hpp"
#include "lidar/sick/connection/session.hpp"
#include "lidar/sick/turns/turn_assembler.hpp"
#include "lidar/sick/connection/udp_receiver.hpp"


namespace lance::lidar::sick
{

class Driver
{
public:
    /* Called on the driver's thread. */
    using OnScan = std::function<void(const Scan&)>;
    using OnImu = std::function<void(const ImuSample&)>;

    struct Ports
    {
        uint16_t commands{2111};
        uint16_t scans{2115};  // ours, where it sends to. 0: any
        uint16_t imu{2116};
    };

    enum class Phase
    {
        Starting,
        Streaming,
        Failed  // and tries again
    };

    struct State
    {
        Phase phase{Phase::Starting};
        std::string problem{"connecting"};  // "" when fine. For people
        TurnAssembler::Counts counts;
        float temperature_c{0.f};
    };

public:
    Driver(std::string address, OnScan on_scan, OnImu on_imu, Ports ports);
    ~Driver();

    Driver(const Driver&) = delete;
    Driver& operator=(const Driver&) = delete;

public:
    /* From any thread. */
    State state() const;

protected:
    using Clock = std::chrono::steady_clock;

protected:
    void run();
    /* These return why it ended. */
    std::string openPorts();
    std::string stream();
    std::string receiveUntilItEnds(Session& session);

    /* These return why a telegram couldn't be used, or "". */
    std::string_view handleScan(Bytes telegram, uint64_t received_ns);
    std::string_view handleImu(Bytes telegram, uint64_t received_ns);

    void reportProblem(const std::string& problem);
    void waitBeforeRetry();

protected:
    const std::string address;
    const OnScan on_scan;
    const OnImu on_imu;
    Ports ports;

    // --- Only the driver's thread ---
    UdpReceiver receiver;
    ColaClient client;
    ClockEstimator clock;
    TurnAssembler assembler;
    ImuCorrection imu;
    Segment segment;

    // --- Shared ---
    mutable std::mutex mutex;
    std::condition_variable stopping;
    State current;
    std::atomic<bool> is_running{true};

    std::thread thread;
};

}  // namespace lance::lidar::sick
