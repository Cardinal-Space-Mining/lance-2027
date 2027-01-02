// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Sets the multiScan136 up and starts it, over its command connection.
//
// Nothing is ever saved in the sensor: switched off and on, it has its old
// settings again. That is why all of them are set at every start, and read back.

#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "lidar/sick/connection/cola_client.hpp"


namespace lance::lidar::sick
{

/* What the sensor says about itself while it runs. */
struct SensorHealth
{
    std::string trouble;  // "" when fine. For people: "its window is dirty"
    float temperature_c{0.f};
};

class Session
{
public:
    explicit Session(ColaClient& client) : client{client} {}

public:
    // These return "", or why it didn't work

    /* Afterwards the sensor sends scans and IMU to this address. */
    std::string start(
        const std::string& send_to,
        uint16_t scan_port,
        uint16_t imu_port);
    std::string stop();
    std::string readHealth(SensorHealth& health);

    /* Known after start(). */
    const std::string& serialNumber() const { return this->serial_number; }
    const std::string& firmware() const { return this->sensor_firmware; }
    /* Settings that it didn't take: "LFPparticle is 1 1F4, not 0 +500". */
    const std::vector<std::string>& differences() const
    {
        return this->settings_not_taken;
    }

protected:
    struct Setting
    {
        std::string name;
        std::string value;
    };

protected:
    std::string identify();
    std::string login();
    /* Makes the settings count, and logs out. */
    std::string apply();
    std::string write(const Setting& setting);
    /* Why the sensor has something else, or "". */
    std::string compare(const Setting& setting);
    std::string callMethod(const std::string& call, const char* good_reply);

protected:
    ColaClient& client;
    std::string serial_number;
    std::string sensor_firmware;
    std::vector<std::string> settings_not_taken;
};

}  // namespace lance::lidar::sick
