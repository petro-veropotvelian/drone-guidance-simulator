#ifndef MAVLINKUDPLINK_H
#define MAVLINKUDPLINK_H

#include <common/mavlink.h>
#include <cstdint>
#include <functional>
#include <netinet/in.h>
#include <string>
#include <sys/socket.h>
#include "mavlink/GeoRef.h"

// Thin wrapper around a non-blocking UDP socket for MAVLink 2 over UDP.
// open() calls connect() to the destination address 
// (even though UDP is "connectionless") — this fixes the default peer 
// for send()/recv() on the SAME file descriptor: the checker/QGC replies
// with an ACK to the address+port from which the last packet arrived
// (usually our ephemeral local port), so recv() on that same fd will
// catch the response.

class CMavlinkUdpLink
{
public:
   CMavlinkUdpLink() = default;
   ~CMavlinkUdpLink();

   CMavlinkUdpLink(const CMavlinkUdpLink&) = delete;
   CMavlinkUdpLink& operator=(const CMavlinkUdpLink&) = delete;

   bool open(const std::string& host, uint16_t port);
   void close();
   bool isOpen() const { return m_fd >= 0; }

   // send any message
   bool sendMsg(mavlink_message_t* m);

   bool sendRaw(const void* buf, uint16_t len);

   void poll(const std::function<void(const mavlink_message_t&)>& onMsg);

   bool sendHeartbeat();

   bool sendGlobalPositionInt(const GeoRef& ref, Coord pos, float altM,
                              Coord vel, float dirRad, uint32_t timeBootMs);

   bool sendAttitude(float dirRad, uint32_t timeBootMs);

   bool sendDropCommand(const GeoRef& ref, Coord pos, float altM, uint8_t confirmation = 0);

private:
   int m_fd{-1};
   std::string m_ip;
   uint16_t m_port {0};
   struct sockaddr_in m_addr{};

   bool connect();
};
#endif // MAVLINKUDPLINK_H