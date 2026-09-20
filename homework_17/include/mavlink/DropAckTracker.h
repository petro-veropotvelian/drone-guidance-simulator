//
#ifndef DROPACKTRACKER_H
#define DROPACKTRACKER_H

#include <chrono>
#include <cstdint>

typedef  std::chrono::steady_clock::time_point TimePoint;

class CDropAckTracker
{
public:
   enum class State { Idle, AwaitingAck };
   enum class TickResult { Idle, ShouldResend, GaveUp };

   CDropAckTracker()
      : m_numberOfAttempts(0), m_command(0),
       m_lastAttempt{}, m_state(State::Idle)
   {
   }

   bool onAckReceived(uint16_t command, bool accepted);
   void start(uint16_t command, TimePoint now);
   TickResult tick(TimePoint now);

   uint8_t getAttemptsNumber() const { return m_numberOfAttempts; }
   bool isAwaitingAck() const { return m_state == State::AwaitingAck; }

private:
   uint8_t   m_numberOfAttempts;
   uint16_t  m_command;
   TimePoint m_lastAttempt;
   State     m_state;

};
#endif // DROPACKTRACKER_H