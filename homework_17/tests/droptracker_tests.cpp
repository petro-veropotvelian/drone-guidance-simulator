#include <gtest/gtest.h>
#include <chrono>
#include "mavlink/DropAckTracker.h"

namespace
{
   constexpr uint16_t SOME_COMMAND = 111;
   constexpr uint16_t WRONG_COMMAND = 404;
} // anonymous namespace

TEST(DropAckTrackerTest, TickWithoutStartReturnsIdle)
{
   std::chrono::steady_clock::time_point T1{};
   CDropAckTracker dropTracker;
   CDropAckTracker::TickResult tickResult = dropTracker.tick(T1);
   ASSERT_EQ(CDropAckTracker::TickResult::Idle, tickResult);
}

TEST(DropAckTrackerTest, TickAfterTooShortPeriodShouldReturnIdle)
{
   CDropAckTracker dropTracker;
   std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
   dropTracker.start(SOME_COMMAND, t0);
   std::chrono::steady_clock::time_point t1 = t0 + std::chrono::milliseconds{150}; 
   CDropAckTracker::TickResult tickResult = dropTracker.tick(t1);
   ASSERT_EQ(CDropAckTracker::TickResult::Idle, tickResult);
}

TEST(DropAckTrackerTest, TickAfterPeriodLongerThanTimeoutShouldResend)
{
   CDropAckTracker dropTracker;
   std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
   dropTracker.start(SOME_COMMAND, t0);
   std::chrono::steady_clock::time_point t1 = t0 + std::chrono::milliseconds{750}; 
   CDropAckTracker::TickResult tickResult = dropTracker.tick(t1);
   ASSERT_EQ(CDropAckTracker::TickResult::ShouldResend, tickResult);
}

TEST(DropAckTrackerTest, TickAfterFiveAttemptsReturnsGaveUp)
{
   CDropAckTracker dropTracker;
   std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
   dropTracker.start(SOME_COMMAND, t0);
   std::chrono::steady_clock::time_point t1 = t0;
   CDropAckTracker::TickResult tickResult;
   for (int i=0; i < 5; i++)
   {
      t1 += std::chrono::milliseconds{501};
      tickResult = dropTracker.tick(t1);
   }
   ASSERT_EQ(CDropAckTracker::TickResult::GaveUp, tickResult);
}

TEST(DropAckTrackerTest, NextTickAfterGiveUpShouldReturnIdle)
{
   CDropAckTracker dropTracker;
   std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
   dropTracker.start(SOME_COMMAND, t0);
   std::chrono::steady_clock::time_point t1 = t0;
   CDropAckTracker::TickResult tickResult;
   for (int i=0; i < 5; i++)
   {
      t1 += std::chrono::milliseconds{501};
      tickResult = dropTracker.tick(t1);
   }
   ASSERT_EQ(CDropAckTracker::TickResult::GaveUp, tickResult);
   t1 += std::chrono::milliseconds{501};
   tickResult = dropTracker.tick(t1);
   ASSERT_EQ(CDropAckTracker::TickResult::Idle, tickResult);
}

TEST(DropAckTrackerTest, CheckOnAckReceivedReturnsTrueForCorrectCommand)
{
   CDropAckTracker dropTracker;
   std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
   dropTracker.start(SOME_COMMAND, t0);
   ASSERT_TRUE(dropTracker.onAckReceived(SOME_COMMAND, true));
}

TEST(DropAckTrackerTest, CheckOnAckReceivedReturnsFalseForWrongCommand)
{
   CDropAckTracker dropTracker;
   std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
   dropTracker.start(SOME_COMMAND, t0);
   ASSERT_FALSE(dropTracker.onAckReceived(WRONG_COMMAND, true));
}

TEST(DropAckTrackerTest, CheckOnAckReceivedReturnsFalseIfCorrectCommandNotAccepted)
{
   CDropAckTracker dropTracker;
   std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
   dropTracker.start(SOME_COMMAND, t0);
   ASSERT_FALSE(dropTracker.onAckReceived(SOME_COMMAND, false));
}

TEST(DropAckTrackerTest, CheckAfterAckReceivedNextTickReturnsIdle)
{
   CDropAckTracker dropTracker;
   std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
   dropTracker.start(SOME_COMMAND, t0);
   ASSERT_TRUE(dropTracker.onAckReceived(SOME_COMMAND, true));
   std::chrono::steady_clock::time_point t1 = t0 + std::chrono::milliseconds{750}; 
   CDropAckTracker::TickResult tickResult = dropTracker.tick(t1);
   ASSERT_EQ(CDropAckTracker::TickResult::Idle, tickResult);
}