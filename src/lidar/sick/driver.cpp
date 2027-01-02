// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "lidar/sick/driver.hpp"

#include <format>

#include "common/log.hpp"
#include "common/profile.hpp"


namespace lance::lidar::sick
{

namespace
{

using namespace std::chrono_literals;

constexpr const char* NAME = "lidar";
constexpr int CONNECT_TIMEOUT_MS = 3000;
constexpr int RECEIVE_BUFFER_BYTES = 4 << 20;
constexpr int RECEIVE_TIMEOUT_MS = 20;
constexpr auto RETRY_AFTER = 3s;
constexpr auto HEALTH_PERIOD = 2s;
// The command connection looks alive for minutes after the sensor lost its
// power, so silence counts. Starting up it takes longer.
constexpr auto LONGEST_SILENCE = 2s;
constexpr auto LONGEST_FIRST_SILENCE = 5s;

}  // namespace


Driver::Driver(std::string address, OnScan on_scan, OnImu on_imu, Ports ports) :
    address{std::move(address)},
    on_scan{std::move(on_scan)},
    on_imu{std::move(on_imu)},
    ports{ports},
    thread{[this]() { this->run(); }}
{
}

Driver::~Driver()
{
    {
        const std::lock_guard lock{this->mutex};
        this->is_running = false;
    }

    this->stopping.notify_all();
    this->receiver.stop();
    this->thread.join();
}

Driver::State Driver::state() const
{
    const std::lock_guard lock{this->mutex};
    return this->current;
}


void Driver::run()
{
    while (this->is_running)
    {
        std::string problem = this->openPorts();
        if (problem.empty())
        {
            problem = this->stream();
        }
        if (!this->is_running)
        {
            return;
        }

        this->reportProblem(problem);
        this->waitBeforeRetry();
    }
}

std::string Driver::openPorts()
{
    if (!this->receiver.ports().empty())
    {
        return "";
    }

    std::string error;

    if (!this->receiver.open(
            {this->ports.scans, this->ports.imu},
            RECEIVE_BUFFER_BYTES,
            error))
    {
        return error + ". Does another program use the LiDAR?";
    }
    if (this->receiver.receiveBufferBytes() < RECEIVE_BUFFER_BYTES / 2)
    {
        LOG_WARN(
            NAME,
            "only {} kB of buffer: scans get lost when the computer is busy. "
            "Raise net.core.rmem_max (Mac: kern.ipc.maxsockbuf)",
            this->receiver.receiveBufferBytes() / 1024);
    }

    this->ports.scans = this->receiver.ports().front();
    this->ports.imu = this->receiver.ports().back();
    return "";
}

std::string Driver::stream()
{
    std::string error;
    if (!this->client.connect(
            this->address,
            this->ports.commands,
            CONNECT_TIMEOUT_MS,
            error))
    {
        return "no LiDAR: " + error;
    }

    Session session{this->client};
    std::string problem = session.start(
        this->client.localAddress(),
        this->ports.scans,
        this->ports.imu);

    if (problem.empty())
    {
        LOG_INFO(
            NAME,
            "connected to {}, serial number {}, firmware {}",
            this->address,
            session.serialNumber(),
            session.firmware());

        for (const std::string& difference : session.differences())
        {
            LOG_WARN(NAME, "a setting that it didn't take: {}", difference);
        }

        problem = this->receiveUntilItEnds(session);
    }
    if (this->client.connected())
    {
        session.stop();
    }

    this->client.disconnect();
    return problem;
}

std::string Driver::receiveUntilItEnds(Session& session)
{
    std::vector<UdpReceiver::Datagram> telegrams;
    Clock::time_point last_scan_at = Clock::now();
    Clock::time_point health_due_at = last_scan_at;
    bool is_first = true;
    std::string_view unusable;
    std::string trouble;
    float temperature_c = 0.f;

    this->assembler.reset();

    while (this->receiver.receive(telegrams, RECEIVE_TIMEOUT_MS) >= 0)
    {
        if (!this->client.poll(0))
        {
            return "it closed the connection";
        }

        const Clock::time_point now = Clock::now();

        for (const UdpReceiver::Datagram& telegram : telegrams)
        {
            const bool is_imu = isImuTelegram(telegram.data);
            const std::string_view problem =
                is_imu
                    ? this->handleImu(telegram.data, telegram.receive_time_ns)
                    : this->handleScan(telegram.data, telegram.receive_time_ns);

            if (!problem.empty())
            {
                unusable = problem;
                LOG_WARN_EVERY(1., NAME, "a telegram not used: {}", problem);
            }
            else if (!is_imu)
            {
                last_scan_at = now;
                is_first = false;
            }
        }

        if (now - last_scan_at >
            (is_first ? LONGEST_FIRST_SILENCE : LONGEST_SILENCE))
        {
            return !unusable.empty()
                       ? std::format("its scans can't be used: {}", unusable)
                   : is_first ? "it sends nothing. Does a firewall block it?"
                              : "no scans any more";
        }
        if (now >= health_due_at)
        {
            SensorHealth health;
            const std::string problem = session.readHealth(health);
            if (!problem.empty())
            {
                return problem;
            }

            trouble = health.trouble;
            temperature_c = health.temperature_c;
            health_due_at = now + HEALTH_PERIOD;
        }

        const std::lock_guard lock{this->mutex};
        this->current = {
            .phase = is_first ? Phase::Starting : Phase::Streaming,
            .problem = is_first ? "waiting for the first scan" : trouble,
            .counts = this->assembler.counts(),
            .temperature_c = temperature_c};
    }

    return "can't receive any more";
}


std::string_view Driver::handleScan(Bytes telegram, uint64_t received_ns)
{
    PROFILE_SCOPE("lidar/telegram");
    const std::string_view problem = read(telegram, this->segment);
    if (!problem.empty())
    {
        return problem;
    }

    this->clock.add(this->segment.sent_us, received_ns);
    const std::optional<Scan> scan =
        this->assembler.add(this->segment, this->clock.offsetNs(received_ns));
    if (scan)
    {
        this->on_scan(*scan);
    }

    return "";
}

std::string_view Driver::handleImu(Bytes telegram, uint64_t received_ns)
{
    ImuReading reading;
    const std::string_view problem = read(telegram, reading);
    if (!problem.empty())
    {
        return problem;
    }

    this->on_imu(
        {.stamp_ns = static_cast<int64_t>(received_ns),
         .acceleration_mps2 = reading.acceleration_mps2.cast<double>(),
         .turn_rate_radps = reading.turn_rate_radps.cast<double>(),
         .orientation = reading.orientation.cast<double>()});
    return "";
}

void Driver::reportProblem(const std::string& problem)
{
    const std::lock_guard lock{this->mutex};
    this->current.phase = Phase::Failed;
    this->current.problem = problem;
}

void Driver::waitBeforeRetry()
{
    std::unique_lock lock{this->mutex};
    this->stopping.wait_for(
        lock,
        RETRY_AFTER,
        [this]() { return !this->is_running; });
}

}  // namespace lance::lidar::sick
