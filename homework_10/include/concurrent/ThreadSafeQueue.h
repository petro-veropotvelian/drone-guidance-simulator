#ifndef THREADSAFEQUEUE_H
#define THREADSAFEQUEUE_H

#include <condition_variable>
#include <mutex>
#include <optional>
#include <queue>
#include <utility>

// Minimal thread-safe FIFO queue used to pass DroneCommand objects from the
// MissionProcessor thread to the DronePhysics thread.
//
// Phase 0 note: in the single-threaded build the queue is exercised by a single
// thread, so blocking never actually blocks. The blocking API (waitAndPop) is
// already here so Phase 1 can switch to threads without touching this class.
template <typename T>
class CThreadSafeQueue
{
public:
   CThreadSafeQueue() = default;
   CThreadSafeQueue(const CThreadSafeQueue&)            = delete;
   CThreadSafeQueue& operator=(const CThreadSafeQueue&) = delete;

   // Push a copy.
   void push(const T& value)
   {
      {
         std::lock_guard<std::mutex> lock(m_mutex);
         m_queue.push(value);
      }
      m_cv.notify_one();
   }

   // Push by move.
   void push(T&& value)
   {
      {
         std::lock_guard<std::mutex> lock(m_mutex);
         m_queue.push(std::move(value));
      }
      m_cv.notify_one();
   }

   // Non-blocking pop. Returns std::nullopt if the queue is empty.
   std::optional<T> tryPop()
   {
      std::lock_guard<std::mutex> lock(m_mutex);
      if (m_queue.empty())
      {
         return std::nullopt;
      }
      T value = std::move(m_queue.front());
      m_queue.pop();
      return value;
   }

   // Blocking pop. Returns std::nullopt only when the queue was stopped while
   // empty (so a waiting physics thread can wake up and exit cleanly).
   std::optional<T> waitAndPop()
   {
      std::unique_lock<std::mutex> lock(m_mutex);
      m_cv.wait(lock, [this] { return !m_queue.empty() || m_stopped; });
      if (m_queue.empty())
      {
         return std::nullopt; // woken by stop()
      }
      T value = std::move(m_queue.front());
      m_queue.pop();
      return value;
   }

   // Wake every waiter so threads blocked in waitAndPop() can exit.
   void stop()
   {
      {
         std::lock_guard<std::mutex> lock(m_mutex);
         m_stopped = true;
      }
      m_cv.notify_all();
   }

   bool empty() const
   {
      std::lock_guard<std::mutex> lock(m_mutex);
      return m_queue.empty();
   }

   std::size_t size() const
   {
      std::lock_guard<std::mutex> lock(m_mutex);
      return m_queue.size();
   }

private:
   mutable std::mutex      m_mutex;
   std::condition_variable m_cv;
   std::queue<T>           m_queue;
   bool                    m_stopped {false};
};

#endif // THREADSAFEQUEUE_H
