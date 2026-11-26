#pragma once

// ============================================================================
// RMG_DIAGNOSTICS - the single switch that decides whether the port's debugging
// output exists in a build at all.
//
// Everything the port writes for itself rather than for the user is compiled
// only when RMG_DIAGNOSTICS is defined:
//     rmg_diag.log        the DiagLog trace
//     *.state             frame dumps of the connection scene
//     *.isopack5.txt      readable dump of the packed map records
//     STEP-TIME lines     per-stage profiling
//     TERRAIN-AUDIT lines the quality counters summarised in the log
//     stage snapshots     SaveStageSnapshot
//
// Two kinds of build define it:
//     * the editor extension's Debug configuration      (FA2sp.sln)
//     * the command-line tool's QA configuration        (MapGenerator.sln)
//
// The two shipped binaries - FA2sp.dll (Release / Release_Chinese) and
// MapGeneratorCli.exe (Release) - are built WITHOUT it. They therefore cannot
// write a diagnostic file even when a stray environment variable asks them to,
// and the compiler drops the arguments of every DiagLog call site instead of
// formatting them. A release run leaves the finished map behind and nothing
// else; inside the editor it leaves nothing at all.
//
// While RMG_DIAGNOSTICS is on, the runtime switches keep working as before:
//     RMG_DIAG=1                 open rmg_diag.log
//     RMG_CAPTURE_*=<path>       write *.state frame dumps
//     RMG_PROFILE_*              write STEP-TIME profiling lines
// ============================================================================

#if defined(RMG_DIAGNOSTICS)
#  define RMG_DEV 1
#else
#  define RMG_DEV 0
#endif

// Wrap one statement (or one comma-free expression) that only exists in a
// diagnostic build. Blocks that need their own preprocessor scope use
// `#if RMG_DEV` directly.
#if RMG_DEV
#  define RMG_DEV_ONLY(statement) statement
#else
#  define RMG_DEV_ONLY(statement) ((void)0)
#endif

namespace MapGenDiag
{
    // Appends one ASCII line to <output>\rmg_diag.log. Diagnostic builds only:
    // in a shipping build the macro below never names it, so the writer is not
    // linked at all.
    void Write(const char* format, ...);
}

// The call sites all spell `DiagLog(...)`. Outside a diagnostic build the whole
// call - argument evaluation included - compiles away.
#if RMG_DEV
#  define DiagLog(...) (::MapGenDiag::Write(__VA_ARGS__))
#else
#  define DiagLog(...) ((void)0)
#endif
