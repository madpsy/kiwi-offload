// pool.hpp: the DSP's worker threads, for boards with several cores (the FlyDog's Pi, the Web-888). kweb's main thread
// owns all state and runs every pass; inside a pass it shares out independent pieces of work with run(n, f): f(0) ..
// f(n - 1), each called once, on this thread and the workers, and all done when run() returns. So only what the pieces of
// one run() share needs care; the rest of kweb stays single-threaded.
// With no workers (one core: the Beagle) no thread is started and run() is a plain loop, in order.
// A piece may call run() itself (a receiver's block shares out its VFOs): its thread does what nobody else takes, and
// waits only for pieces another thread is already working on.
// share(false) keeps everything on the calling thread for now, the workers asleep: little work is done with fewer
// wake-ups that way, and leaves the other cores to whoever needs them.
#pragma once
#include <algorithm>
#include <condition_variable>
#include <mutex>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>
#ifdef __linux__
#include <pthread.h>
#include <time.h>
#endif

class Pool {
public:
    Pool() = default;
    ~Pool()
    {
        { std::lock_guard<std::mutex> l(m_); stop_ = true; }
        work_.notify_all();
        for (auto &t : th_) t.join();
    }
    Pool(const Pool &) = delete; Pool &operator=(const Pool &) = delete;
    // threads in all, the caller's included (once, before the first run(); the workers inherit its scheduling class)
    void start(int threads)
    {
        for (int i = 1; i < threads; i++) {
            th_.emplace_back([this] { worker(); });
#ifdef __linux__
            pthread_setname_np(th_.back().native_handle(), ("kweb-dsp" + std::to_string(i)).c_str());
#endif
        }
    }
    int threads() const { return 1 + (int) th_.size(); }         // there are
    int sharing() const { return on_ ? threads() : 1; }          // in use now
    void share(bool on) { on_ = on; }                            // (the caller's thread, between two run()s)
    double worker_cpu_ms() const                                 // the workers' CPU time so far
    {
        double ms = 0;
#ifdef __linux__
        for (auto &t : th_) { clockid_t c; timespec ts;
            if (!pthread_getcpuclockid(const_cast<std::thread &>(t).native_handle(), &c) && !clock_gettime(c, &ts)) ms += ts.tv_sec * 1e3 + ts.tv_nsec / 1e6; }
#endif
        return ms;
    }

    template <class F> void run(int n, F &&f)
    {
        if (!on_ || th_.empty() || n < 2) { for (int i = 0; i < n; i++) f(i); return; }
        Job j; j.fn = [](void *c, int i) { (*static_cast<std::remove_reference_t<F> *>(c))(i); }; j.ctx = (void *) &f; j.n = n; j.left = n;
        std::unique_lock<std::mutex> l(m_);
        jobs_.push_back(&j);
        for (int k = std::min(n - 1, idle_); k > 0; k--) work_.notify_one();
        while (j.next < j.n) piece(j, l);
        done_.wait(l, [&] { return j.left == 0; });
    }

private:
    struct Job { void (*fn)(void *, int) = nullptr; void *ctx = nullptr; int n = 0, next = 0, left = 0; };
    void piece(Job &j, std::unique_lock<std::mutex> &l)          // (locked) take the job's next piece and do it
    {
        const int i = j.next++;
        if (j.next == j.n) for (size_t k = 0; k < jobs_.size(); k++) if (jobs_[k] == &j) { jobs_.erase(jobs_.begin() + (long) k); break; }
        l.unlock(); j.fn(j.ctx, i); l.lock();
        if (--j.left == 0) done_.notify_all();                   // (j may be gone once the lock is let go)
    }
    void worker()
    {
        std::unique_lock<std::mutex> l(m_);
        for (;;) {
            idle_++; work_.wait(l, [&] { return stop_ || !jobs_.empty(); }); idle_--;
            if (stop_) return;
            piece(*jobs_.front(), l);
        }
    }
    std::vector<std::thread> th_;
    std::mutex m_;
    std::condition_variable work_, done_;
    std::vector<Job *> jobs_;                   // with pieces nobody has taken yet (the oldest first)
    int idle_ = 0;
    bool stop_ = false, on_ = true;
};
