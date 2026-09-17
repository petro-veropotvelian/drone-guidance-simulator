// Unit tests for CThreadSafeQueue<T>
//
// Covers single-threaded FIFO semantics plus the concurrent producer/consumer
// behaviour the threaded build relies on. Build the suite with the Debug preset
// so these run under the sanitizers (TSan in particular).
#include "concurrent/ThreadSafeQueue.h"
#include <gtest/gtest.h>
#include <atomic>
#include <thread>
#include <vector>

TEST(CThreadSafeQueue, FifoOrderViaTryPop)
{
   CThreadSafeQueue<int> q;
   EXPECT_TRUE(q.empty());
   q.push(1);
   q.push(2);
   q.push(3);
   EXPECT_EQ(q.size(), 3u);
   EXPECT_EQ(q.tryPop().value(), 1);
   EXPECT_EQ(q.tryPop().value(), 2);
   EXPECT_EQ(q.tryPop().value(), 3);
   EXPECT_FALSE(q.tryPop().has_value()); // empty -> nullopt
}

TEST(CThreadSafeQueue, StopUnblocksEmptyWaiter)
{
   CThreadSafeQueue<int> q;
   std::atomic<bool> returned{false};
   std::thread waiter([&] {
      auto v = q.waitAndPop(); // blocks until stop()
      returned = !v.has_value();
   });
   q.stop();
   waiter.join();
   EXPECT_TRUE(returned.load());
}

TEST(CThreadSafeQueue, SingleProducerSingleConsumer)
{
   CThreadSafeQueue<int> q;
   constexpr int N = 50000;
   std::atomic<long long> sum{0};
   std::thread consumer([&] {
      while (auto v = q.waitAndPop())
      {
         sum += *v;
      }
   });
   long long expected = 0;
   for (int i = 1; i <= N; ++i)
   {
      q.push(i);
      expected += i;
   }
   while (!q.empty())
   {
      std::this_thread::yield();
   }
   q.stop();
   consumer.join();
   EXPECT_EQ(sum.load(), expected);
}

TEST(CThreadSafeQueue, MultipleProducersSingleConsumer)
{
   CThreadSafeQueue<int> q;
   constexpr int P = 4, PER = 20000;
   std::vector<std::thread> producers;
   for (int p = 0; p < P; ++p)
   {
      producers.emplace_back([&] {
         for (int i = 0; i < PER; ++i)
         {
            q.push(1);
         }
      });
   }
   std::atomic<int> count{0};
   std::thread consumer([&] {
      while (auto v = q.waitAndPop())
      {
         count += *v;
      }
   });
   for (auto& t : producers)
   {
      t.join();
   }
   while (!q.empty())
   {
      std::this_thread::yield();
   }
   q.stop();
   consumer.join();
   EXPECT_EQ(count.load(), P * PER);
}