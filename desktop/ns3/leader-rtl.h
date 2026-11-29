#ifndef UAVLNQ_LEADER_RTL_H
#define UAVLNQ_LEADER_RTL_H

#include "live-mesh-trace.h"

#include <ardupilotmega/mavlink.h>
#include <zmq.hpp>
#include <limits>
#include <set>

class LeaderRtl {
public:
    LeaderRtl(const std::vector<ns3::Ipv4Address>& addresses,
              const std::vector<ns3::Ptr<ns3::Socket>>& sockets,
              LiveMeshTrace& trace)
        : addresses(addresses), sockets(sockets), trace(trace) {}

    void Request(const std::vector<uint8_t>& bridgeMessage) {
        if (started || bridgeMessage[1] != 0 || sockets.empty())
            return;

        mavlink_message_t parser{}, message{};
        mavlink_status_t parserStatus{}, status{};
        for (size_t i = 2; i < bridgeMessage.size(); ++i) {
            if (mavlink_frame_char_buffer(&parser, &parserStatus, bridgeMessage[i], &message, &status)
                    == MAVLINK_FRAMING_OK && IsReturn(message, 0)) {
                started = true;
                Send(0);
                return;
            }
        }
    }

    void Receive(const mavlink_message_t& message, ns3::Ipv4Address source, uint32_t follower,
                 uint32_t size, zmq::socket_t* publisher) {
        if (!started || follower == 0 || source != addresses.front() || !IsReturn(message, follower + 1))
            return;

        trace.Receive(0, follower, message.msgid, size, MAV_CMD_NAV_RETURN_TO_LAUNCH);
        if (publisher && delivered.insert(follower).second) {
            uint8_t bytes[MAVLINK_MAX_PACKET_LEN];
            const auto length = mavlink_msg_to_send_buffer(bytes, &message);
            publisher->send(zmq::message_t(bytes, length), zmq::send_flags::none);
            std::cout << "Leader RTL delivered to follower " << follower + 1 << '\n';
        }
    }

private:
    static bool IsReturn(const mavlink_message_t& message, uint8_t target) {
        if (message.msgid != MAVLINK_MSG_ID_MISSION_ITEM || message.sysid != 1 ||
            message.compid != MAV_COMP_ID_AUTOPILOT1)
            return false;
        mavlink_mission_item_t item{};
        mavlink_msg_mission_item_decode(&message, &item);
        return item.command == MAV_CMD_NAV_RETURN_TO_LAUNCH && item.frame == MAV_FRAME_MISSION &&
               item.target_system == target && item.target_component == MAV_COMP_ID_AUTOPILOT1;
    }

    void Send(unsigned attempt) {
        bool hasPending = false;
        for (uint32_t follower = 1; follower < addresses.size(); ++follower) {
            if (delivered.count(follower))
                continue;
            hasPending = true;
            mavlink_message_t message{};
            const float unused = std::numeric_limits<float>::quiet_NaN();
            mavlink_msg_mission_item_pack(1, MAV_COMP_ID_AUTOPILOT1, &message, follower + 1,
                                          MAV_COMP_ID_AUTOPILOT1, 0, MAV_FRAME_MISSION,
                                          MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 1,
                                          unused, unused, unused, unused, unused, unused, unused,
                                          MAV_MISSION_TYPE_MISSION);
            uint8_t bytes[MAVLINK_MAX_PACKET_LEN];
            const auto length = mavlink_msg_to_send_buffer(bytes, &message);
            trace.Send(sockets.front(), ns3::Create<ns3::Packet>(bytes, length), 0, follower,
                       addresses[follower], message.msgid, MAV_CMD_NAV_RETURN_TO_LAUNCH);
        }
        // Model retransmissions as separate packets and count any losses in the live trace.
        if (hasPending && attempt < 3)
            ns3::Simulator::Schedule(ns3::Seconds(1u << attempt), &LeaderRtl::Send, this, attempt + 1);
    }

    const std::vector<ns3::Ipv4Address>& addresses;
    const std::vector<ns3::Ptr<ns3::Socket>>& sockets;
    LiveMeshTrace& trace;
    bool started = false;
    std::set<uint32_t> delivered;
};

#endif
