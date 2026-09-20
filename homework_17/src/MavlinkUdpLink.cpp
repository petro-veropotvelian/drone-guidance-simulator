#include "mavlink/MavlinkUdpLink.h"

#include <sys/socket.h>   // socket(), connect(), send(), recv()
#include <netinet/in.h>   // struct sockaddr_in, htons()
#include <arpa/inet.h>    // inet_pton() — рядок "127.0.0.1" -> бінарну адресу
#include <sys/types.h>
#include <unistd.h>       // close()
#include <cerrno>         // errno, EAGAIN/EWOULDBLOCK — перевіряти після rec
#include <cstdint>
#include <cstring>
#include <iostream>
#include "mavlink/GeoRef.h"

namespace
{
   constexpr uint8_t kSysId = 1;
   constexpr uint8_t kCompId = MAV_COMP_ID_AUTOPILOT1;
} // anonymous namespace

CMavlinkUdpLink::~CMavlinkUdpLink()
{
   close();
}

void CMavlinkUdpLink::close()
{
   if (m_fd >= 0)
   {
      ::close(m_fd);
      m_fd = -1;
   }
}

bool CMavlinkUdpLink::open(const std::string& host, uint16_t port)
{
   close();
   m_ip = host;
   m_port = port;
   m_fd = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0);
   if (m_fd < 0)
   {
      perror("CMavlinkUdpLink - failed to create socket.");
      return false;
   }
   if (!connect())
   {
      close();
      return false;
   }
   return true;
}

bool CMavlinkUdpLink::sendRaw(const void* buf, uint16_t len)
{
   if (m_fd < 0)
   {
      return false;
   }
   if (len == 0)
   {
      return false;
   }
   ssize_t sent = sendto(m_fd, buf, len, 0,
                         reinterpret_cast<sockaddr*>(&m_addr), sizeof(m_addr));
   return (sent == (ssize_t)len);
}

bool CMavlinkUdpLink::connect()
{
   memset(&m_addr, 0, sizeof(m_addr));
   m_addr.sin_family = AF_INET;
   m_addr.sin_port = htons(m_port);
   if (inet_pton(AF_INET, m_ip.c_str(), &m_addr.sin_addr) != 1)
   {
      std::cerr << "Invalid IP: " << m_ip << "\n";
      return false;
   }
   if (::connect(m_fd, reinterpret_cast<sockaddr*>(&m_addr), sizeof(m_addr)) < 0)
   {
      return false;
   }
   return true;
}

bool CMavlinkUdpLink::sendMsg(mavlink_message_t* m)
{
   uint8_t buf[MAVLINK_MAX_PACKET_LEN];
   uint16_t len = mavlink_msg_to_send_buffer(buf, m);
   return sendRaw(buf, len);
}

bool CMavlinkUdpLink::sendHeartbeat()
{
   mavlink_message_t msg;
   mavlink_msg_heartbeat_pack(
               kSysId, kCompId, &msg,
               MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_INVALID,
               0, 0, MAV_STATE_ACTIVE);
   return sendMsg(&msg);
}

void CMavlinkUdpLink::poll(const std::function<void(const mavlink_message_t&)>& onMsg)
{
   mavlink_message_t msg;
   mavlink_status_t st;
   uint8_t in[512];
   int n = recv(m_fd, in, sizeof(in), 0 /*flags*/);
   for (int i=0; i<n; ++i)
   {
      if (mavlink_parse_char(MAVLINK_COMM_0, in[i], &msg, &st))
      {
         onMsg(msg);
      }
   }
}

bool CMavlinkUdpLink::sendGlobalPositionInt(const GeoRef& ref, Coord pos, float altM,
                                           Coord vel, float dirRad,
                                           uint32_t timeBootMs)
{
   mavlink_message_t msg;
   GeoPos gp = ref.toGlobal(pos);
   mavlink_msg_global_position_int_pack(
         kSysId,
         kCompId,
         &msg,
         timeBootMs,
         gp.latE7,
         gp.lonE7,
         static_cast<int32_t>(altM * 1000.0f),
         static_cast<int32_t>(altM * 1000.0f),
         static_cast<int16_t>(vel.y * 100.0f), //  Because in our coordinate system `Coord.x` is East and `Coord.y`
         static_cast<int16_t>(vel.x * 100.0f), //  is North, but MAVLink expects `vx` is North and `vy` is East.
         0,
         headingToCompassCdeg(dirRad)
   );
   return sendMsg(&msg);
}

bool CMavlinkUdpLink::sendAttitude(float dirRad, uint32_t timeBootMs)
{
   mavlink_message_t msg;
   mavlink_msg_attitude_pack(
         kSysId,
         kCompId,
         &msg,
         timeBootMs,
         0/*roll*/,
         0/*pitch*/,
         headingToYawRad(dirRad),
         0/*rollspeed*/,
         0/*pitchspeed*/,
         0/*yawspeed*/
   );
   return sendMsg(&msg);
}

bool CMavlinkUdpLink::sendDropCommand(const GeoRef& ref, Coord pos, float altM, uint8_t confirmation)
{
   mavlink_message_t msg;
   GeoPos gp = ref.toGlobal(pos);
   float lat = static_cast<float>(gp.latE7) / 1e7f;
   float lon = static_cast<float>(gp.lonE7) / 1e7f;
   mavlink_msg_command_long_pack(
         kSysId,
         kCompId,
         &msg,
         0/*target_system*/,
         0/*target_component*/,
         MAV_CMD_USER_1,
         confirmation,
         0/*param1*/,
         0/*param2*/,
         0/*param3*/,
         0/*param4*/,
         lat/*param5*/,
         lon/*param6*/,
         altM/*param7*/
   );
   return sendMsg(&msg);
}