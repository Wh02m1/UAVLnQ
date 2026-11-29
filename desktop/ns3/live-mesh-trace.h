#ifndef UAVLNQ_LIVE_MESH_TRACE_H
#define UAVLNQ_LIVE_MESH_TRACE_H

#include "ns3/internet-module.h"
#include "ns3/mobility-module.h"
#include "ns3/trace-helper.h"

#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <optional>
#include <sstream>
#include <sys/socket.h>
#include <utility>
#include <vector>

inline void CaptureDronePackets(ns3::PcapHelperForDevice& capture,
                                const ns3::NetDeviceContainer& devices,
                                const std::string& manualPrefix) {
    const char* results = std::getenv("UAVLNQ_RESULTS_DIR");
    if (!results || !*results) {
        capture.EnablePcapAll(manualPrefix);
        return;
    }

    const std::string prefix = std::string(results) + "/network data capture/drone-";
    for (uint32_t i = 0; i < devices.GetN(); ++i) {
        const std::string filename = prefix + std::to_string(i + 1) + ".pcap";
        capture.EnablePcap(filename, devices.Get(i), false, true);
    }
}

class LiveMeshTrace {
public:
    void Start(const std::string& directory,
               const std::vector<ns3::Ptr<ns3::MobilityModel>>& mobilityModels) {
        mobility = &mobilityModels;
        if (const char* descriptor = std::getenv("UAVLNQ_TRACE_FD")) {
            char* end = nullptr;
            const auto fd = std::strtol(descriptor, &end, 10);
            if (end != descriptor && *end == '\0' && fd >= 0 &&
                fd <= std::numeric_limits<int>::max()) {
                socketFd = static_cast<int>(fd);
            }
        }
        archive.open(directory + "/live-network.csv");
        if (!archive)
            std::cerr << "Could not open " << directory << "/live-network.csv.\n";
        Snapshot(false);
    }

    void Finish() {
        Snapshot(true);
    }

    void Send(ns3::Ptr<ns3::Socket> source, ns3::Ptr<ns3::Packet> packet,
              uint32_t sender, uint32_t receiver, ns3::Ipv4Address address,
              uint32_t messageId, std::optional<uint16_t> command = std::nullopt) {
        const auto size = packet->GetSize();
        if (source->SendTo(packet, 0, ns3::InetSocketAddress(address, 20000)) >= 0)
            Record("tx", sender, receiver, messageId, size, command);
    }

    void Receive(uint32_t sender, uint32_t receiver, uint32_t messageId, uint32_t size,
                 std::optional<uint16_t> command = std::nullopt) {
        Record("rx", sender, receiver, messageId, size, command);
    }

private:
    struct LinkTotals {
        uint64_t sent = 0;
        uint64_t received = 0;
    };

    std::ofstream archive;
    int socketFd = -1;
    uint64_t skipped = 0;
    std::map<std::pair<uint32_t, uint32_t>, LinkTotals> links;
    const std::vector<ns3::Ptr<ns3::MobilityModel>>* mobility = nullptr;

    bool Enabled() const {
        return archive || socketFd >= 0;
    }

    void Emit(const std::string& line) {
        if (archive)
            archive << line << '\n';
        if (socketFd >= 0 &&
            send(socketFd, line.data(), line.size(), MSG_DONTWAIT | MSG_NOSIGNAL) < 0)
            ++skipped;
    }

    static std::ostringstream Event(const char* type) {
        std::ostringstream row;
        row << std::fixed << std::setprecision(6) << type << ',' << ns3::Simulator::Now().GetSeconds();
        return row;
    }

    void Record(const char* type, uint32_t sender, uint32_t receiver,
                uint32_t messageId, uint32_t size, std::optional<uint16_t> command) {
        if (!Enabled())
            return;
        auto& counts = links[{sender, receiver}];
        if (type[0] == 't')
            ++counts.sent;
        else
            ++counts.received;
        auto row = Event(type);
        row << ',' << sender + 1 << ',' << receiver + 1 << ',' << messageId << ',' << size;
        if (command)
            row << ',' << *command;
        Emit(row.str());
    }

    void EmitSparseTotals() {
        // Keep each datagram small and send only links that have carried traffic.
        auto row = Event("links");
        unsigned count = 0;
        for (const auto& [link, totals] : links) {
            row << ',' << link.first + 1 << ',' << link.second + 1
                << ',' << totals.sent << ',' << totals.received;
            if (++count == 32) {
                Emit(row.str());
                row = Event("links");
                count = 0;
            }
        }
        if (count)
            Emit(row.str());
    }

    void Snapshot(bool finished) {
        if (!Enabled())
            return;
        auto positions = Event("positions");
        for (const auto& model : *mobility) {
            const auto p = model->GetPosition();
            positions << ',' << p.x << ',' << p.y;
        }
        Emit(positions.str());

        if (mobility->size() != 3)
            EmitSparseTotals();
        auto totals = Event("totals");
        totals << ',' << finished << ',' << skipped;
        if (mobility->size() == 3) {
            for (uint32_t sender = 0; sender < 3; ++sender) {
                for (uint32_t receiver = 0; receiver < 3; ++receiver) {
                    if (sender != receiver) {
                        const auto& link = links[{sender, receiver}];
                        totals << ',' << link.sent << ',' << link.received;
                    }
                }
            }
        }
        Emit(totals.str());
        if (archive)
            archive.flush();
        if (!finished)
            ns3::Simulator::Schedule(ns3::Seconds(0.2), &LiveMeshTrace::Snapshot, this, false);
    }
};

#endif
