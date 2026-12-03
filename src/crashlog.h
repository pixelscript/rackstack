/**
 * @file crashlog.h
 * @brief Boot-stage breadcrumbs + fault capture in backup SRAM.
 *
 * Every boot step records a stage number. If the CPU faults, the handler saves
 * the stage, the faulting PC and the fault registers to backup SRAM (which
 * survives a reset but not a power cycle) and resets. On the next boot the
 * firmware sees the record and starts in SAFE MODE instead: no audio, the
 * rings show where it died, the web programmer's Device console prints it,
 * and HostLink runs so the module can be reflashed directly.
 *
 * Adapted from Athanor. The record is tagged with Rackstack's own magic, so
 * another firmware's record is never mistaken for ours. The same pre-main
 * hook also enables the D2 SRAM clocks and the separate Bus/Usage/MemManage
 * fault vectors.
 */
#pragma once

#include <cstdint>

namespace rackstack {
namespace crash {

enum Stage : uint32_t
{
    kStaticInit   = 1,
    kMainStart    = 2,
    kHwInit       = 3,
    kEngineInit   = 4,
    kTunerInit    = 5,
    kSettings     = 6,
    kHostSetup    = 7,
    kPresets      = 8,
    kLoopSetup    = 9,
    kFirstFrame   = 10,
    kAudioStarted = 11,
    kFirstTick    = 12,
    kAudioEnter   = 13,   // audio callback sub-stages
    kAudioEngine  = 14,
    kAudioDone    = 15,
    kSdIrs        = 16,   // reading cabs from the card (main loop)
    kSdIrsDone    = 17,
    kRunning      = 20,   // survived 5 s: healthy
};

struct Record
{
    uint32_t magic;
    uint32_t stage;
    uint32_t crashed;    // 1 = the previous boot faulted
    uint32_t kind;       // 1 hard, 2 bus, 3 usage, 4 memmanage
    uint32_t pc, lr, cfsr, hfsr, bfar;
    uint32_t count;
};

extern volatile Record* const rec;

inline void Mark(uint32_t s) { rec->stage = s; }

/** True if the previous boot crashed (record is then latched for display). */
bool PreviousBootCrashed();

/** Clears the crashed flag (call once safe mode has captured it). */
void Acknowledge();

} // namespace crash
} // namespace rackstack
