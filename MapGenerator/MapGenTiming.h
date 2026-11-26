#pragma once

#include "MapGenDiag.h"

#include <array>
#include <chrono>
#include <cstdio>
#include <windows.h>

// Per-stage / per-operation profiling. Compiled into a shipping build as an
// inert shell: Enabled() and DetailEnabled() are compile-time false, so a
// release run never formats a STEP-TIME line. See MapGenDiag.h.
namespace MapGenTiming
{
    inline bool Enabled()
    {
#if RMG_DEV
        static const bool enabled = GetEnvironmentVariableA("RMG_PROFILE_STAGES", nullptr, 0) != 0;
        return enabled;
#else
        return false;
#endif
    }

    inline bool DetailEnabled()
    {
#if RMG_DEV
        static const bool enabled = GetEnvironmentVariableA("RMG_PROFILE_DETAIL", nullptr, 0) != 0;
        return enabled;
#else
        return false;
#endif
    }

    inline int NextDetailId()
    {
#if RMG_DEV
        static thread_local int id = 0;
        return DetailEnabled() ? ++id : 0;
#else
        return 0;
#endif
    }

    // Each scope measures consecutive steps. Nested scopes may break down
    // a parent step, so readers aggregate elapsed time within one scope.
    class Steps
    {
    public:
        explicit Steps(const char* scope, int attempt = 0)
            : scope_(Enabled() ? scope : nullptr), attempt_(attempt)
        {
            if (scope_) start_ = Clock::now();
        }

        void Mark(const char* step)
        {
#if RMG_DEV
            if (!scope_) return;
            const auto now = Clock::now();
            const auto microseconds = std::chrono::duration_cast<std::chrono::microseconds>(now - start_).count();
            std::printf("STEP-TIME scope=%s step=%s attempt=%d us=%lld\n",
                scope_, step, attempt_, static_cast<long long>(microseconds));
            start_ = Clock::now();
#else
            (void)step;
#endif
        }

    private:
        using Clock = std::chrono::steady_clock;
        const char* scope_;
        int attempt_;
        Clock::time_point start_{};
    };

    // A nested Step suspends its caller's bucket and resumes it on return.
    // Report once per operation so timing repeated searches adds little I/O.
    template<std::size_t Count>
    class Breakdown
    {
        using Clock = std::chrono::steady_clock;

    public:
        Breakdown(const char* scope, int attempt, const char* const (&labels)[Count])
            : scope_(DetailEnabled() ? scope : nullptr), attempt_(attempt), labels_(labels)
        {
            if (scope_) last_ = Clock::now();
        }

        Breakdown(const Breakdown&) = delete;
        Breakdown& operator=(const Breakdown&) = delete;

        ~Breakdown()
        {
#if RMG_DEV
            if (!scope_) return;
            Pause();
            for (std::size_t step = 0; step < Count; ++step) {
                if (!calls_[step]) continue;
                const auto us = std::chrono::duration_cast<std::chrono::microseconds>(elapsed_[step]).count();
                std::printf("STEP-TIME scope=%s step=%s attempt=%d us=%lld calls=%u\n",
                    scope_, labels_[step], attempt_, static_cast<long long>(us), calls_[step]);
            }
#endif
        }

        void Begin(std::size_t step)
        {
            if (!scope_) return;
            Switch(step);
            ++calls_[step];
        }

        void Pause()
        {
            if (scope_) Switch(Count);
        }

        class Step
        {
        public:
            Step(Breakdown& timing, std::size_t step) : Step(&timing, step) {}
            Step(Breakdown* timing, std::size_t step)
                : timing_(timing && timing->scope_ ? timing : nullptr), previous_(timing_ ? timing_->active_ : Count)
            {
                if (timing_) timing_->Begin(step);
            }

            Step(const Step&) = delete;
            Step& operator=(const Step&) = delete;

            ~Step()
            {
                if (timing_) timing_->Switch(previous_);
            }

        private:
            Breakdown* timing_;
            std::size_t previous_;
        };

    private:
        void Switch(std::size_t step)
        {
            const auto now = Clock::now();
            if (active_ < Count) elapsed_[active_] += now - last_;
            last_ = now;
            active_ = step;
        }

        const char* scope_;
        int attempt_;
        const char* const (&labels_)[Count];
        std::size_t active_ = Count;
        Clock::time_point last_{};
        std::array<Clock::duration, Count> elapsed_{};
        std::array<unsigned, Count> calls_{};
    };
}
