#ifndef PIMUTEX_H
#define PIMUTEX_H

// A mutex with priority inheritance, for data shared with the real-time control thread.
//
// With a plain std::mutex, a normal-priority thread holding the lock can be preempted by
// other normal work while the real-time thread waits for it (priority inversion). With
// PTHREAD_PRIO_INHERIT the holder temporarily runs at the waiter's priority until it unlocks.
// Satisfies BasicLockable/Lockable, so std::lock_guard, std::unique_lock and
// std::condition_variable_any work with it.

#include <pthread.h>
#include <stdexcept>

class PiMutex
{
public:
    PiMutex()
    {
        pthread_mutexattr_t attr;
        pthread_mutexattr_init(&attr);
        pthread_mutexattr_setprotocol(&attr, PTHREAD_PRIO_INHERIT);
        const int rc = pthread_mutex_init(&m_mutex, &attr);
        pthread_mutexattr_destroy(&attr);
        if (rc != 0)
        {
            throw std::runtime_error("PiMutex: pthread_mutex_init failed");
        }
    }
    ~PiMutex() { pthread_mutex_destroy(&m_mutex); }
    PiMutex(const PiMutex&) = delete;
    PiMutex& operator=(const PiMutex&) = delete;

    void lock() { pthread_mutex_lock(&m_mutex); }
    void unlock() { pthread_mutex_unlock(&m_mutex); }
    bool try_lock() { return pthread_mutex_trylock(&m_mutex) == 0; }

private:
    pthread_mutex_t m_mutex;
};

#endif   // PIMUTEX_H
