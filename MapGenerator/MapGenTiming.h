#pragma once

#include "MapGenDiag.h"

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <windows.h>

// Stage clocks are disabled in the shipping build. A CLI build with
// RmgReleaseTiming can measure the Release solver, including its workers,
// without enabling the other QA diagnostics or changing candidate selection.
namespace MapGenTiming
{
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
    // A timeline saves the state at the same boundary that ends the step.
    // Give all nested main-thread clocks the same elapsed time with the
    // serialization removed. Worker searches keep their normal clocks.
    class StepTrace {
        using Clock = std::chrono::steady_clock;
    public:
        using Callback = void(*)(const void*,const char*,const char*,int,int64_t);
        StepTrace(const void* context, Callback callback)
            : previous_(active_), context_(context), callback_(callback)
        {
            if (callback_) active_ = this;
        }
        ~StepTrace() { active_ = previous_; }
        StepTrace(const StepTrace&) = delete;
        StepTrace& operator=(const StepTrace&) = delete;

        static auto Now() { return Clock::now() - captureTime_; }
        static bool Capturing() { return capturing_; }
        static void Record(const char* scope,const char* step,int attempt,int64_t us)
        {
            if (!active_ || capturing_) return;
            const auto before = Clock::now();
            capturing_ = true;
            active_->callback_(active_->context_,scope,step,attempt,us);
            capturing_ = false;
            captureTime_ += Clock::now() - before;
        }

    private:
        static inline thread_local StepTrace* active_ = nullptr;
        static inline thread_local Clock::duration captureTime_{};
        static inline thread_local bool capturing_ = false;
        StepTrace* previous_;
        const void* context_;
        Callback callback_;
    };
#endif

    inline bool Enabled()
    {
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
        static const bool enabled = GetEnvironmentVariableA("RMG_PROFILE_STAGES", nullptr, 0) != 0
            || GetEnvironmentVariableA("RMG_CAPTURE_TIMELINE", nullptr, 0) != 0;
        return enabled;
#else
        return false;
#endif
    }

    inline bool DetailEnabled()
    {
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
        static const bool enabled = GetEnvironmentVariableA("RMG_PROFILE_DETAIL", nullptr, 0) != 0;
        return enabled;
#else
        return false;
#endif
    }

    inline int NextDetailId()
    {
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
        static thread_local int id = 0;
        return DetailEnabled() ? ++id : 0;
#else
        return 0;
#endif
    }

    enum class MapOperation { Capture, NativeAudit, NativeImageSurvey, WheelGraph, WheelRoutes, Count };

    inline bool IsWholeMap(int width, int height, size_t cells)
    {
        // Each pair of diagonals has width and width-1 physical cells.
        return width > 0 && height > 0 && cells == static_cast<uint64_t>(height)*(2ull*width-1);
    }

#if RMG_DEV || defined(RMG_RELEASE_TIMING)
    inline bool TrackMapOperations()
    {
        static const bool enabled = GetEnvironmentVariableA("RMG_PROFILE_FULL_MAP",nullptr,0) != 0;
        return enabled;
    }

    struct MapOperationTotals {
        std::atomic<uint64_t> calls{0};
        std::atomic<uint64_t> microseconds{0};
    };
    inline std::array<MapOperationTotals,static_cast<size_t>(MapOperation::Count)> mapOperationTotals;
#endif

    // Most of these counters cover the complete physical map. A route
    // search instead traverses the accessible part of its wheel graph.
    class MapOperationTimer
    {
        using Clock = std::chrono::steady_clock;
    public:
        MapOperationTimer(MapOperation operation, bool include = true)
        {
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
            if (include && TrackMapOperations() && !StepTrace::Capturing()) {
                total_ = &mapOperationTotals[static_cast<size_t>(operation)];
                start_ = Clock::now();
            }
#else
            (void)operation;
            (void)include;
#endif
        }
        ~MapOperationTimer()
        {
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
            if (total_) {
                const auto elapsed = std::chrono::duration_cast<std::chrono::microseconds>(Clock::now()-start_);
                total_->calls.fetch_add(1,std::memory_order_relaxed);
                total_->microseconds.fetch_add(static_cast<uint64_t>(elapsed.count()),std::memory_order_relaxed);
            }
#endif
        }
    private:
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
        MapOperationTotals* total_ = nullptr;
        Clock::time_point start_{};
#endif
    };

    // Each scope measures consecutive steps. Nested scopes may break down
    // a parent step, so readers aggregate elapsed time within one scope.
    class Steps
    {
    public:
        explicit Steps(const char* scope, int attempt = 0, bool countMapOperations = false)
            : scope_(Enabled() ? scope : nullptr), attempt_(attempt)
        {
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
            if (scope_) start_ = StepTrace::Now();
            countMapOperations_ = scope_ && countMapOperations && TrackMapOperations();
            if (countMapOperations_) previousMapOperations_ = ReadMapOperations();
#else
            (void)countMapOperations;
#endif
        }

        void Mark(const char* step)
        {
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
            if (!scope_) return;
            const auto now = StepTrace::Now();
            const auto microseconds = std::chrono::duration_cast<std::chrono::microseconds>(now - start_).count();
            std::printf("STEP-TIME scope=%s step=%s attempt=%d us=%lld\n",
                scope_, step, attempt_, static_cast<long long>(microseconds));
            if (countMapOperations_) {
                constexpr const char* names[]{"capture","native-audit","native-image-survey","wheel-graph","wheel-routes"};
                const auto current = ReadMapOperations();
                for (size_t i = 0; i < current.size(); ++i) {
                    const auto calls = current[i].calls-previousMapOperations_[i].calls;
                    if (!calls) continue;
                    const auto us = current[i].microseconds-previousMapOperations_[i].microseconds;
                    std::printf("MAP-WORK scope=%s step=%s attempt=%d operation=%s calls=%llu us=%llu\n",
                        scope_,step,attempt_,names[i],static_cast<unsigned long long>(calls),static_cast<unsigned long long>(us));
                }
                previousMapOperations_ = current;
            }
            StepTrace::Record(scope_,step,attempt_,microseconds);
            start_ = StepTrace::Now();
#else
            (void)step;
#endif
        }

    private:
        using Clock = std::chrono::steady_clock;
        const char* scope_;
        int attempt_;
        Clock::time_point start_{};
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
        struct RecordedOperation { uint64_t calls = 0, microseconds = 0; };
        using OperationSnapshot = std::array<RecordedOperation,static_cast<size_t>(MapOperation::Count)>;
        static OperationSnapshot ReadMapOperations()
        {
            OperationSnapshot current{};
            for (size_t i = 0; i < current.size(); ++i) {
                current[i] = {mapOperationTotals[i].calls.load(std::memory_order_relaxed),
                    mapOperationTotals[i].microseconds.load(std::memory_order_relaxed)};
            }
            return current;
        }
        bool countMapOperations_ = false;
        OperationSnapshot previousMapOperations_{};
#endif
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
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
            if (scope_) last_ = StepTrace::Now();
#endif
        }

        Breakdown(const Breakdown&) = delete;
        Breakdown& operator=(const Breakdown&) = delete;

        ~Breakdown()
        {
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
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
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
            const auto now = StepTrace::Now();
            if (active_ < Count) elapsed_[active_] += now - last_;
            last_ = now;
            active_ = step;
#else
            (void)step;
#endif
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
