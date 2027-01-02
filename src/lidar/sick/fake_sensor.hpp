// Cardinal Space Mining Club, LANCE 2027. MIT license.

// For tests: a multiScan136 on this computer. Answers commands like ours with
// firmware 2.3.0 did on 22 November 2026, and sends the telegrams that it sent.

#pragma once

#include <arpa/inet.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <csignal>
#include <cstring>
#include <fstream>
#include <iterator>
#include <map>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "lidar/sick/connection/cola_client.hpp"


namespace lance::lidar::sick
{

using Recorded = std::vector<std::vector<uint8_t>>;

/* Five turns and the IMU samples between them. Each telegram lies behind the
 * time it arrived (8 bytes), its port (2) and its length (4). */
inline Recorded recordedTelegrams()
{
    std::ifstream file{
        std::string{TEST_DATA_DIR} + "/five_turns.mscap",
        std::ios::binary};
    const std::vector<char> bytes{std::istreambuf_iterator<char>{file}, {}};
    Recorded telegrams;
    size_t at = 8;

    while (at + 14 <= bytes.size())
    {
        uint32_t length = 0;
        std::memcpy(&length, &bytes[at + 10], sizeof(length));
        at += 14;
        telegrams.emplace_back(
            bytes.begin() + static_cast<long>(at),
            bytes.begin() + static_cast<long>(at + length));
        at += length;
    }

    return telegrams;
}

class FakeSensor
{
public:
    FakeSensor() : listening{::socket(AF_INET, SOCK_STREAM, 0)}
    {
        std::signal(SIGPIPE, SIG_IGN);  // the driver may hang up any time

        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        socklen_t size = sizeof(address);
        auto* const any = reinterpret_cast<sockaddr*>(&address);

        if (::bind(this->listening, any, size) < 0 ||
            ::listen(this->listening, 1) < 0 ||
            ::getsockname(this->listening, any, &size) < 0)
        {
            throw std::runtime_error{"no port for the fake sensor"};
        }

        this->port = ntohs(address.sin_port);
        this->thread = std::thread{[this]() { this->serve(); }};
    }

    ~FakeSensor()
    {
        this->is_running = false;
        this->thread.join();
        ::close(this->listening);
    }

public:
    /* Hangs up and sends nothing, until it is switched on again. */
    void setPower(bool is_on) { this->is_on = is_on; }

    std::vector<std::string> commands()
    {
        const std::lock_guard lock{this->mutex};
        return this->received;
    }

public:
    uint16_t port{0};
    std::atomic<bool> is_ignoring_filters{false};

protected:
    void serve()
    {
        while (this->is_running)
        {
            pollfd incoming{this->listening, POLLIN, 0};
            if (::poll(&incoming, 1, 10) <= 0)
            {
                continue;
            }

            const int client = ::accept(this->listening, nullptr, nullptr);

            if (this->is_on)
            {
                this->talk(client);
            }

            ::close(client);
        }
    }

    void talk(int client)
    {
        std::string unread;
        this->is_logged_in = false;

        while (this->is_running && this->is_on)
        {
            pollfd readable{client, POLLIN, 0};
            if (::poll(&readable, 1, 10) > 0)
            {
                char chunk[1024];
                const ssize_t size = ::recv(client, chunk, sizeof(chunk), 0);
                if (size <= 0)
                {
                    return;
                }

                unread.append(chunk, static_cast<size_t>(size));
            }

            size_t end = 0;
            while ((end = unread.find('\x03')) != std::string::npos)
            {
                const std::string reply =
                    "\x02" + this->answer(unread.substr(1, end - 1)) + "\x03";
                unread.erase(0, end + 1);
                ::send(client, reply.data(), reply.size(), 0);
            }

            if (this->values["ScanDataEnable"] == "1")
            {
                this->sendTelegrams();
            }
        }
    }

    std::string answer(const std::string& command)
    {
        const std::lock_guard lock{this->mutex};
        this->received.push_back(command);
        const Telegram telegram = parseTelegram(command);

        if (telegram.name == "SetAccessMode")
        {
            this->is_logged_in = telegram.argument(1) == "F4724744";
            return std::string{"sAN SetAccessMode "} +
                   (this->is_logged_in ? "1" : "0");
        }
        if (telegram.name == "Run")
        {
            this->is_logged_in = false;
            return "sAN Run 1";
        }
        if (telegram.type == "sRN")
        {
            return this->values.contains(telegram.name)
                       ? "sRA " + telegram.name + " " +
                             this->values[telegram.name]
                       : "sFA 3";
        }
        if (!this->is_logged_in)
        {
            return "sFA A";
        }
        if (telegram.type == "sMN")
        {
            return "sAN " + telegram.name + " 0";
        }
        if (!this->is_ignoring_filters || !telegram.name.starts_with("LFP"))
        {
            this->values[telegram.name] = asPrinted(telegram);
        }

        return "sWA " + telegram.name;
    }

    /* It prints every number in hexadecimal, negative ones as 32 bits. */
    static std::string asPrinted(const Telegram& telegram)
    {
        std::ostringstream text;

        for (size_t i = 0; i < telegram.arguments.size(); i++)
        {
            text << (i ? " " : "") << std::hex << std::uppercase
                 << static_cast<uint32_t>(
                        parseNumber(telegram.arguments[i]).value_or(0));
        }

        return text.str();
    }

    void sendTelegrams()
    {
        static const Recorded TELEGRAMS = recordedTelegrams();
        const Telegram target =
            parseTelegram("sRA - " + this->values["ScanDataEthSettings"]);
        const int from = ::socket(AF_INET, SOCK_DGRAM, 0);
        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        address.sin_port = htons(
            static_cast<uint16_t>(parseNumber(target.argument(5)).value_or(0)));

        for (const std::vector<uint8_t>& telegram : TELEGRAMS)
        {
            ::sendto(
                from,
                telegram.data(),
                telegram.size(),
                0,
                reinterpret_cast<sockaddr*>(&address),
                sizeof(address));
        }

        ::close(from);
    }

protected:
    int listening;
    std::thread thread;
    std::atomic<bool> is_running{true};
    std::atomic<bool> is_on{true};
    bool is_logged_in{false};

    std::mutex mutex;
    std::vector<std::string> received;
    // What ours answers. It prints nothing for a setting that it doesn't know
    std::map<std::string, std::string> values{
        {        "DeviceIdent", "9 multiScan 8 2.3.0.0R"},
        {       "SerialNumber",             "8 23170008"},
        {             "DevSta",                      "3"},
        {        "OPcurtmpdev",               "41E86666"},
        {"ContaminationResult",                    "0 0"}
    };
};

}  // namespace lance::lidar::sick
