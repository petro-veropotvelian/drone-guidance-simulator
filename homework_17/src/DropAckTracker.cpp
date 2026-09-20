#include "mavlink/DropAckTracker.h"
#include <cstdint>
#include <chrono>

namespace 
{
   constexpr std::chrono::milliseconds kRetryTimeout{500};
   constexpr uint8_t kMaxAttempts{5};
} // anonymous namespace

using TimePoint = std::chrono::steady_clock::time_point;
void CDropAckTracker::start(uint16_t command, TimePoint now)
{
   if (0 == m_command)
   {
      m_command = command;
      m_numberOfAttempts++;
      m_lastAttempt = now;
      m_state = State::AwaitingAck;
   }
}

CDropAckTracker::TickResult CDropAckTracker::tick(TimePoint now)
{
   if (m_state != State::AwaitingAck)
   {
      return TickResult::Idle;
   }
   if (now - m_lastAttempt < kRetryTimeout)
   {
      return TickResult::Idle;
   }
   if (m_numberOfAttempts >= kMaxAttempts)
   {
      m_state = State::Idle;
      return TickResult::GaveUp;
   }
   ++m_numberOfAttempts;
   m_lastAttempt = now;
   return TickResult::ShouldResend;
}


 bool CDropAckTracker::onAckReceived(uint16_t command, bool accepted)
 {
   if (m_state != State::AwaitingAck || command != m_command)
   {
      return false;
   }
   if (!accepted)
   {
      return false;
   }
   m_state = State::Idle;
   return true;
}
