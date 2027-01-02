// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "lidar/sick/connection/session.hpp"

#include <arpa/inet.h>

#include <array>
#include <bit>
#include <format>


namespace lance::lidar::sick
{

namespace
{

constexpr int REPLY_TIMEOUT_MS = 3000;
// The factory's password for "Authorized Client", as the sensor wants it
constexpr const char* PASSWORD = "F4724744";

// Numbers with a sign are decimal, all others hexadecimal. Checked on firmware
// 2.3.0. Where the operating instructions say something else, the sensor is
// right: the box is in mm, not in 1/10 mm.
constexpr std::array<std::array<const char*, 2>, 11> SETTINGS{
    {
     {"FREchoFilter", "2"},  // the last echo only: behind dust
        {"LFPlayerFilter",
         "1 1 1 1 1 1 0 1 1 1 1 1 1 1 0 1 1"},            // no fine ones
        {"LMPoutputRange", "1 +1250 -1800000 +1800000"},  // all around
        {"LFPradialDistanceRangeFilter", "0 +0 +200000"},
     {"LFPcubicareafilter", "0 -20000 +20000 -20000 +20000 -20000 +20000"},
     {"LFPparticle", "0 +500"},
     {"MCSenseLevel", "0"},  // the fog filter
        {"LFPmovingAveragingFilter", "0 +2"},
     {"LFPintervalFilter", "0 +4"},
     {"ContaminationConfig", "0 +3 2 +255 1 1 1 1 1 1 1 1 1 1 1 1 1 1"},
     {"TSCRole", "0"},  // no time server: clock_estimator.hpp is better
    }
};

/* "10.11.11.60" and 2115 as the sensor wants them, or "" if that's no address. */
std::string destination(const std::string& address, uint16_t port)
{
    in_addr parsed{};
    if (::inet_pton(AF_INET, address.c_str(), &parsed) != 1)
    {
        return "";
    }

    const auto bytes = std::bit_cast<std::array<uint8_t, 4>>(parsed.s_addr);
    return std::format(
        "1 +{} +{} +{} +{} +{}",
        bytes[0],
        bytes[1],
        bytes[2],
        bytes[3],
        port);
}

/* Negative numbers come back as 32 bits: "-20000" as "FFFFB1E0". */
bool isSame(const Telegram& reply, const std::string& value)
{
    const Telegram wanted = parseTelegram("sWN name " + value);
    if (reply.arguments.size() != wanted.arguments.size())
    {
        return false;
    }

    for (size_t i = 0; i < wanted.arguments.size(); i++)
    {
        const auto got = parseNumber(reply.arguments[i]);
        const auto want = parseNumber(wanted.arguments[i]);
        if (!got || static_cast<uint32_t>(*got) != static_cast<uint32_t>(*want))
        {
            return false;
        }
    }

    return true;
}

}  // namespace


std::string Session::start(
    const std::string& send_to,
    uint16_t scan_port,
    uint16_t imu_port)
{
    const std::string scans_to = destination(send_to, scan_port);
    if (scans_to.empty())
    {
        return "can't send to '" + send_to + "': not an address";
    }

    const std::array<Setting, 4> stream{
        {
         {"ScanDataFormat", "2"},  // "Compact"
            {"ScanDataPreformatting", "1"},
         {"ScanDataEthSettings", scans_to},
         {"ImuDataEthSettings", destination(send_to, imu_port)},
         }
    };

    std::string problem = this->identify();
    if (!problem.empty() || !(problem = this->login()).empty())
    {
        return problem;
    }

    // Without the stream there is nothing. With another filter it still works
    for (const Setting& setting : stream)
    {
        if (!(problem = this->write(setting)).empty())
        {
            return problem;
        }
    }
    for (const auto& [name, value] : SETTINGS)
    {
        this->write({name, value});
    }

    this->callMethod("mCLsetscancfglist 0", "0");  // no interlacing

    if (!(problem = this->apply()).empty() ||
        !(problem = this->login()).empty())
    {
        return problem;
    }

    for (const Setting& setting : stream)
    {
        if (!(problem = this->compare(setting)).empty())
        {
            return problem;
        }
    }

    this->settings_not_taken.clear();

    for (const auto& [name, value] : SETTINGS)
    {
        problem = this->compare({name, value});
        if (!problem.empty())
        {
            this->settings_not_taken.push_back(problem);
        }
    }

    if (!(problem = this->write({"ScanDataEnable", "1"})).empty() ||
        !(problem = this->write({"ImuDataEnable", "1"})).empty() ||
        !(problem = this->apply()).empty() ||
        !(problem = this->login()).empty() ||
        !(problem = this->callMethod("LMCstartmeas", "0")).empty())
    {
        return problem;
    }

    return this->apply();
}

std::string Session::stop()
{
    std::string problem = this->login();
    if (!problem.empty() ||
        !(problem = this->write({"ScanDataEnable", "0"})).empty() ||
        !(problem = this->write({"ImuDataEnable", "0"})).empty())
    {
        return problem;
    }

    return this->apply();
}

std::string Session::readHealth(SensorHealth& health)
{
    constexpr int NORMAL = 3;
    constexpr int SERVICE_RECOMMENDED = 5;  // and everything above is worse

    const auto read = [this](const char* name)
    {
        return this->client.request(
            std::string{"sRN "} + name,
            REPLY_TIMEOUT_MS);
    };

    const Result state = read("DevSta");
    const Result temperature = read("OPcurtmpdev");
    const Result window = read("ContaminationResult");
    if (!state.ok() || !temperature.ok() || !window.ok())
    {
        return "it doesn't say how it is: " + state.describe();
    }

    health = SensorHealth{};
    const int64_t state_number =
        parseNumber(state.reply.argument(0)).value_or(NORMAL);

    if (window.reply.argument(0) != "0" || window.reply.argument(1) != "0")
    {
        health.trouble = "its window is dirty";
    }
    else if (state_number >= SERVICE_RECOMMENDED)
    {
        health.trouble = std::format("it reports trouble {}", state_number);
    }

    // A float, printed as its bits
    health.temperature_c = std::bit_cast<float>(static_cast<uint32_t>(
        parseNumber(temperature.reply.argument(0)).value_or(0)));
    return "";
}


std::string Session::identify()
{
    const Result identity =
        this->client.request("sRN DeviceIdent", REPLY_TIMEOUT_MS);
    const Result serial =
        this->client.request("sRN SerialNumber", REPLY_TIMEOUT_MS);
    if (!identity.ok() || !serial.ok())
    {
        return "it doesn't say who it is: " + identity.describe();
    }

    // "9 multiScan 8 2.3.0.0R": each text behind its length
    this->sensor_firmware = identity.reply.argument(3);
    this->serial_number = serial.reply.argument(1);
    return "";
}

std::string Session::login()
{
    return this->callMethod(std::string{"SetAccessMode 3 "} + PASSWORD, "1");
}

std::string Session::apply() { return this->callMethod("Run", "1"); }

std::string Session::write(const Setting& setting)
{
    const Result result = this->client.request(
        "sWN " + setting.name + " " + setting.value,
        REPLY_TIMEOUT_MS);
    return result.ok() ? "" : setting.name + ": " + result.describe();
}

std::string Session::compare(const Setting& setting)
{
    const Result result =
        this->client.request("sRN " + setting.name, REPLY_TIMEOUT_MS);
    if (!result.ok())
    {
        return setting.name + ": " + result.describe();
    }

    return isSame(result.reply, setting.value)
               ? ""
               : "'" + result.reply.raw + "' instead of " + setting.value;
}

std::string Session::callMethod(const std::string& call, const char* good_reply)
{
    const Result result = this->client.request("sMN " + call, REPLY_TIMEOUT_MS);
    const std::string name = call.substr(0, call.find(' '));

    if (!result.ok())
    {
        return name + ": " + result.describe();
    }

    return result.reply.argument(0) == good_reply ? "" : name + ": refused";
}

}  // namespace lance::lidar::sick
