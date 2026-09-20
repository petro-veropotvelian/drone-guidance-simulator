// Homework for the twenty-second lesson of the C++ for MilTech course
// Homework 11: drone autopilot over UART + GPIO.
#include "core/AnalyticalSolver.h"
#include "core/TableSolver.h"
#include "core/Autopilot.h"
#include "dto/Coord.h"
#include "dto/DroneConfig.h"
#include "gpio/GpioLine.h"
#include "link/drone_link.h"
#include "mavlink/DropAckTracker.h"
#include "mavlink/GeoRef.h"
#include "mavlink/MavlinkUdpLink.h"
#include "uart/UartLink.h"
#include "json.hpp"

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

using namespace dlink;
using json = nlohmann::json;

namespace
{
std::atomic<bool> g_running{true};
void onSigint(int /*signum*/) { g_running = false; }

struct Args
{
   std::string uartDev   = "/tmp/ttyA";
   std::string gpiochip;
   unsigned    startLine = 24;
   unsigned    dropLine  = 23;
   std::string mavlinkHost = "127.0.0.1";
   unsigned    mavlinkPort = 14550;
};

void printUsage()
{
   std::fprintf(stderr,
      "Usage: drone_autopilot11 --uart <dev> --gpiochip <name> "
      "[--start-line N] [--drop-line N]"
      " [--mavlink-host <host>] [--mavlink-port N]\n"
      "  --uart       serial port (default /tmp/ttyA for sim)\n"
      "  --gpiochip   name of the gpio-sim chip, that the checker prints at startup,\n"
      "               or gpiochip0 on a real board (required)\n"
      "  --start-line START line number(default 24)\n"
      "  --drop-line  DROP line number (default 23)\n"
      "  --mavlink-host  IP address of the host running QGroundControl (default 127.0.0.1)\n"
      "  --mavlink-port  port for receiving UDP messages (default 14550)"
   );
}

bool parseArgs(int argc, char* argv[], Args& out)
{
   for (int i = 1; i < argc; ++i)
   {
      const std::string a = argv[i];
      auto next = [&](const char* name) -> const char*
      {
         if (i + 1 >= argc)
         {
            std::fprintf(stderr, "Missing value for %s\n", name);
            return nullptr;
         }
         return argv[++i];
      };

      if      (a == "--uart")          { if (auto v = next("--uart"))         out.uartDev   = v; else return false; }
      else if (a == "--gpiochip")      { if (auto v = next("--gpiochip"))     out.gpiochip  = v; else return false; }
      else if (a == "--start-line")    { if (auto v = next("--start-line"))   out.startLine = std::strtoul(v, nullptr, 10); else return false; }
      else if (a == "--drop-line")     { if (auto v = next("--drop-line"))    out.dropLine  = std::strtoul(v, nullptr, 10); else return false; }
      else if (a == "--mavlink-host")  { if (auto v = next("--mavlink-host")) out.mavlinkHost  = v; else return false; }
      else if (a == "--mavlink-port")  { if (auto v = next("--mavlink-port")) out.mavlinkPort  = std::strtoul(v, nullptr, 10); else return false; }
      else
      {
         std::fprintf(stderr, "Unknown argument: %s\n", a.c_str());
         return false;
      }
   }
   if (out.gpiochip.empty())
   {
      printUsage();
      return false;
   }
   return true;
}

void printAmmo(const AmmoCfg& a)
{
   std::printf("[ammo] name=%.16s mass=%.3f drag=%.3f lift=%.3f hitR=%.2f nTargets=%u\n",
              a.name, a.mass, a.drag, a.lift, a.hitRadius, a.nTargets);
}

void printConfig(const DroneCfg &cfg)
{
   std::printf("[config] atk_spd=%.3f acc_pth=%.3f ang_spd=%.3f trn_trshld=%.3f t_step=%.3f t_scale=%3.f\n",
   cfg.attackSpeed, cfg.accelerationPath, cfg.angularSpeed, cfg.turnThreshold, cfg.timeStep, cfg.timeScale);
}

void printTelemetry(const Telemetry& t)
{
   std::printf("[telemetry] t=%ums pos=(%.2f,%.2f) z=%.2f v=%.2f dir=%.3f state=%u\n",
              t.t_ms, t.x, t.y, t.z, t.speed, t.dir, t.state);
}

void printTarget(const TargetPos& tp)
{
   std::printf("[target] id=%u pos=(%.2f,%.2f)\n", tp.id, tp.x, tp.y);
}

// One line in simulation.json — composed from the tick telemetry, the autopilot's decision,
// and AutopilotStepInfo (state/selected target/points for the log).
struct SimStepRecord
{
   int    stepIdx        {0};
   double simTime        {0.0};
   Coord  dronePos       {};
   float  droneDir       {0.0f};
   float  droneSpeed     {0.0f};
   Drone::CurrentState state {Drone::UNKNOWN};
   int    selectedTgtIdx {-1};
   bool   wasAmmoDropped {false};
   Coord  dropPoint      {};
   Coord  aimPoint       {};
   Coord  predictedTarget{};
};

// Aligns state codes with those used in HW9/10
int jsonStateCode(Drone::CurrentState s)
{
   switch (s)
   {
      case Drone::STOPPED:      return 0;
      case Drone::TURNING:      return 1;
      case Drone::ACCELERATING: return 2;
      case Drone::MOVING:       return 3;
      case Drone::DECELERATING: return 4;
      default:                  return -1; // UNKNOWN
   }
}

bool writeSimulationJson(const std::vector<SimStepRecord> &steps, const std::string &path)
{
   json root;
   root["totalSteps"] = steps.size();

   json arr = json::array();
   for (const SimStepRecord &s : steps)
   {
      json js;
      js["position"]          = { {"x", s.dronePos.x}, {"y", s.dronePos.y} };
      js["direction"]         = s.droneDir;
      js["state"]             = jsonStateCode(s.state);
      js["targetIndex"]       = s.selectedTgtIdx;
      js["timeSecSinceStart"] = s.simTime;
      js["dropPoint"]         = { {"x", s.dropPoint.x}, {"y", s.dropPoint.y} };
      js["aimPoint"]          = { {"x", s.aimPoint.x}, {"y", s.aimPoint.y} };
      js["predictedTarget"]   = { {"x", s.predictedTarget.x}, {"y", s.predictedTarget.y} };
      arr.push_back(js);
   }
   root["steps"] = arr;

   std::ofstream fout(path);
   if (!fout.is_open()) return false;
   fout << root.dump(2);
   return fout.good();
}

} // namespace

int main(int argc, char* argv[])
{
   Args args;
   if (!parseArgs(argc, argv, args)) return EXIT_FAILURE;

   std::signal(SIGINT, onSigint);

   CUartLink uart;
   if (!uart.open(args.uartDev))
   {
      std::fprintf(stderr, "Failed to open UART %s\n", args.uartDev.c_str());
      return EXIT_FAILURE;
   }

   CGpioLine startLine, dropLine;
   if (!startLine.requestOutput(args.gpiochip, args.startLine, "drone-start") ||
       !dropLine.requestOutput(args.gpiochip, args.dropLine, "drone-drop"))
   {
      std::fprintf(stderr, "Failed to request GPIO lines on %s\n", args.gpiochip.c_str());
      return EXIT_FAILURE;
   }

   CMavlinkUdpLink mavlink_udp;
   if (!mavlink_udp.open(args.mavlinkHost, args.mavlinkPort))
   {
      std::fprintf(stderr, "Failed to establish UDP connection on %s:%u\n", args.mavlinkHost.c_str(), args.mavlinkPort);
   }
   // Analytical ballistic solver — self-contained, does not require
   // ballistic_table.txt next to the binary
   //CAutopilot autopilot(std::make_unique<CAnalyticalSolver>());
   auto solver = std::make_unique<CTableSolver>("ballistic_table.txt");
   if (!solver->isValid())
   {
      std::fprintf(stderr, "Failed to load ballistic_table.txt\n");
      return EXIT_FAILURE;
   }
   CAutopilot autopilot(std::move(solver));

   startLine.set(true);
   std::printf("[autopilot] START asserted on %s:%u, waiting for telemetry...\n",
              args.gpiochip.c_str(), args.startLine);

   // Fail-safe independent of PKT_RESULT: if the checker for some reason
   // never sends a verdict (connection drop, failure), without this our loop
   // would hang forever and simulation.json would never be written.
   // Slightly longer than the 90-second mission limit — to give PKT_RESULT
   // a chance to arrive naturally first.
   const auto missionStart = std::chrono::steady_clock::now();
   constexpr auto kMissionTimeout = std::chrono::seconds(95);

   using clock  = std::chrono::steady_clock;
   const std::chrono::seconds interval(1);   // set 1 second interval
   auto last_send = clock::now() - interval; // to send immediately after start if necessary

   std::vector<SimStepRecord> steps;
   int stepIdx = 0;
   CDropAckTracker dropTracker;

   // Drop point coordinates
   Coord dropPoint{};
   float dropAltitude{0.0f};

   bool dropTriggered = false;
   bool missionResultReceived = false;
   GeoRef geoRef;
   while (g_running)
   {
      if (std::chrono::steady_clock::now() - missionStart > kMissionTimeout)
      {
         std::fprintf(stderr, "[autopilot] forced timeout -- PKT_RESULT never arrived, "
                              "writing simulation.json with %zu accumulated steps anyway\n",
                     steps.size());
         g_running = false;
         break;
      }
      uart.poll([&](uint8_t type, const uint8_t* payload, uint8_t len)
      {
         switch (type)
         {
         case PKT_AMMO:
            if (len == sizeof(AmmoCfg))
            {
               AmmoCfg ammo;
               std::memcpy(&ammo, payload, sizeof(ammo));
               printAmmo(ammo);
               const AmmoParams params{ammo.mass, ammo.drag, ammo.lift};
               autopilot.setAmmo(params, ammo.hitRadius, ammo.nTargets);
            }
            break;
         case PKT_CONFIG:
            if (len == sizeof(DroneCfg))
            {
               DroneCfg cfg;
               std::memcpy(&cfg, payload, sizeof(cfg));
               printConfig(cfg);
               const AutopilotLimits limits{cfg.attackSpeed,
                                            cfg.accelerationPath,
                                            cfg.angularSpeed,
                                            cfg.turnThreshold,
                                            cfg.timeStep};
               autopilot.setLimits(limits);
            }
            else
            {
               std::fprintf(stderr, "[warn] PKT_CONFIG: expected %zu bytes, received %u\n",
                   sizeof(DroneCfg), len);
            }
            break;

         case PKT_TELEMETRY:
            if (len == sizeof(Telemetry))
            {
               Telemetry t;
               std::memcpy(&t, payload, sizeof(t));
               printTelemetry(t);

               const AutopilotTelemetry telem{Coord{t.x, t.y}, t.z, t.speed, t.dir, static_cast<float>(t.t_ms/1000)};
               const AutopilotDecision decision = autopilot.step(telem);

               Control cmd{decision.accel, decision.turnRate};
               uart.sendStruct(PKT_CONTROL, cmd);
               if (mavlink_udp.isOpen())
               {
                  if (!mavlink_udp.sendGlobalPositionInt(geoRef, Coord{t.x, t.y}, t.z,
                                                            Coord{t.vx, t.vy}, t.dir,
                                                            static_cast<uint32_t>(t.t_ms)))
                  {
                     std::fprintf(stderr, "Failed to send GLOBAL_POSITION_INT message via UDP\n");
                  }
                  if (!mavlink_udp.sendAttitude(t.dir, static_cast<uint32_t>(t.t_ms)))
                  {
                     std::fprintf(stderr, "Failed to send ATTITUDE message via UDP\n");
                  }
               }

               const AutopilotStepInfo &info = autopilot.lastStepInfo();
               SimStepRecord rec;
               rec.stepIdx         = stepIdx++;
               rec.simTime         = telem.timeSec;
               rec.dronePos        = telem.pos;
               rec.droneDir        = telem.dir;
               rec.droneSpeed      = telem.speed;
               rec.state           = info.state;
               rec.selectedTgtIdx  = info.selectedTargetIndex;
               rec.wasAmmoDropped  = decision.shouldDrop;
               rec.dropPoint       = info.dropPoint;
               rec.aimPoint        = info.aimPoint;
               rec.predictedTarget = info.predictedTarget;
               steps.push_back(rec);

               if (decision.shouldDrop && !dropTriggered)
               {
                  dropTriggered = true;
                  std::printf("[autopilot] DROP TRIGGERED at t=%.2fs pos=(%.2f,%.2f)\n",
                              telem.timeSec, telem.pos.x, telem.pos.y);
                  dropLine.pulse(200000);
                  std::printf("[autopilot] DROP pulse() returned\n");
                  if (mavlink_udp.isOpen())
                  {
                     if (!mavlink_udp.sendDropCommand(geoRef, Coord{t.x, t.y}, t.z))
                     {
                        std::fprintf(stderr, "Failed to send MAV_CMD_USER1 command via UDP\n");
                     }
                     dropPoint.x = t.x;
                     dropPoint.y = t.y;
                     dropAltitude = t.z;
                     dropTracker.start(MAV_CMD_USER_1, clock::now());
                  }
               }
            }
            break;

         case PKT_TARGET:
            if (len == sizeof(TargetPos))
            {
               TargetPos tp;
               std::memcpy(&tp, payload, sizeof(tp));
               printTarget(tp);
               autopilot.updateTarget(static_cast<int>(tp.id), Coord{tp.x, tp.y});
            }
            break;

         case PKT_RESULT:
            if (len == sizeof(Result))
            {
               Result r;
               std::memcpy(&r, payload, sizeof(r));
               std::printf("[result] hit=%u target=%u miss=%.2fm t=%ums\n",
                            r.hit, r.targetId, r.miss_m, r.drop_t_ms);
               missionResultReceived = true;
               //if (missionResultReceived && !dropTracker.isAwaitingAck())
               //{
               //   g_running = false;
               //}
            }
            break;

         default:
            std::fprintf(stderr, "[warn] unknown packet type 0x%02X len=%u\n", type, len);
            break;
         }
      });
      if (mavlink_udp.isOpen())
      {
         mavlink_udp.poll([&](const mavlink_message_t &m){
               if (m.msgid == MAVLINK_MSG_ID_COMMAND_ACK)
               {
                  mavlink_command_ack_t ack;
                  mavlink_msg_command_ack_decode(&m, &ack);
                  dropTracker.onAckReceived(ack.command, ack.result == MAV_RESULT_ACCEPTED);
               }
         });
         auto now = clock::now();
         if (now - last_send >= interval)
         {
            if (!mavlink_udp.sendHeartbeat())
            {
               std::fprintf(stderr, "Failed to send HEARTBEAT message via UDP\n");
            }
            last_send = now;
         }
         CDropAckTracker::TickResult tickResult = dropTracker.tick(now);
         if (tickResult == CDropAckTracker::TickResult::ShouldResend)
         {
            if (!mavlink_udp.sendDropCommand(geoRef, dropPoint, dropAltitude))
            {
               std::fprintf(stderr, "Failed to send MAV_CMD_USER1 command via UDP; %u attempt\n",
               dropTracker.getAttemptsNumber());
            }
         }
         else if (tickResult == CDropAckTracker::TickResult::GaveUp)
         {
            std::fprintf(stderr, "[autopilot] DROP: no ACK after %u attempts\n",
                         dropTracker.getAttemptsNumber());
         }
      }
      if (missionResultReceived && !dropTracker.isAwaitingAck())
      {
         g_running = false;
      }
   }
   if (!writeSimulationJson(steps, "simulation.json"))
   {
      std::fprintf(stderr, "Failed to write simulation.json\n");
   }
   startLine.set(false);
   std::printf("[autopilot] shutting down\n");
   return EXIT_SUCCESS;
}