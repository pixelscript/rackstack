/**
 * @file rack_dsp.h
 * @brief Rackstack audio engine: guitar amp, speaker cabinet and room.
 *
 *   in -> input gain -> AMP (x2, true stereo) -> CAB (impulse response)
 *      -> ROOM (early reflections + short tail) -> level -> out
 *
 * Three amps, each a chain of valve-style stages around that amp family's
 * own tone stack, run at four times the sample rate so the distortion
 * does not alias. They are circuit-inspired models, not captures.
 *
 * Pure DSP, no hardware dependencies (host-testable).
 */
#pragma once

#include <cstddef>
#include <cstdint>

namespace rackstack {

enum AmpModel : int { kAmpRound = 0, kAmpChime, kAmpPunch, kAmpCount };
enum CabSlot  : int { kCabA = 0, kCabB, kCabC, kCabCount };
enum RoomSize : int { kRoomSmall = 0, kRoomMedium, kRoomLarge, kRoomCount };
enum Stage    : int { kStageAmpCab = 0, kStageAmpOnly, kStageCabOnly, kStageCount };
enum InputMode: int { kInStereo = 0, kInMonoLeft, kInSum, kInputCount };

struct Params
{
    int   amp    = kAmpRound;
    int   cab    = kCabA;
    int   room_size = kRoomSmall;
    float drive  = 0.40f;     /* 0..1 */
    float level  = 0.60f;     /* 0..1 */
    float bass   = 0.50f;
    float middle = 0.50f;
    float treble = 0.50f;
    float room   = 0.20f;     /* 0..1, 0 = dry */
    float input_gain_db = 12.0f;   /* 0..30: brings the source up to the amp's input */
    int   stage  = kStageAmpCab;
    int   input  = kInStereo;
    bool  bypass = false;
};

/* ── Cabinet impulse responses ─────────────────────────────────────────
 * The cab runs at half the sample rate (24 kHz), which covers a guitar
 * speaker's whole range and halves the cost. An IR is kCabTaps samples at
 * that rate: 16 ms, which holds a cab's direct sound and its low resonance. */
constexpr int   kCabTaps = 384;
constexpr float kCabRate = 24000.0f;

/** Built-in cab for an amp / slot pair: a synthesised speaker response
 *  (resonance, cone break-up, roll-off), not a recording. */
void SynthCab(int amp, int cab, float* taps);
const char* SynthCabName(int amp, int cab);

/** Load a WAV file (PCM 16/24/32-bit or 32-bit float, any channel count,
 *  any sample rate) as a cab IR: first channel, leading silence trimmed,
 *  resampled to 24 kHz, cut to kCabTaps with a fade, level-matched to the
 *  built-in cabs. @return false if the data is not a usable WAV. */
bool LoadWavIr(const uint8_t* data, size_t len, float* taps);

/* ── Tone stack ────────────────────────────────────────────────────────
 * The passive bass / middle / treble network of each amp family, as a
 * third-order filter derived from its component values (D. Yeh's
 * analysis). The controls interact as they do on the amps. */
struct ToneCoefs { double b[4] = {1, 0, 0, 0}, a[4] = {1, 0, 0, 0}; };
void DesignToneStack(int amp, float bass, float middle, float treble, double fs, ToneCoefs& out);

/* ── Building blocks ───────────────────────────────────────────────── */

/* Every rate change (the amp's 2x oversampling, the cab's half rate) uses
 * one 49-tap half-band filter: apart from the centre tap (0.5) only its odd
 * taps are non-zero, so each direction costs 24 multiplies, not 49. */
constexpr int kHbTaps   = 24;    /* non-zero odd taps                     */
constexpr int kHbCenter = 12;    /* centre tap's delay, in input samples  */

/** N-tap FIR on a doubled circular buffer (contiguous dot products). */
template <int N>
struct FirLine
{
    float buf[2 * N] = {};
    int   pos = 0;
    inline void Push(float x)
    {
        pos = (pos == 0) ? N - 1 : pos - 1;
        buf[pos] = buf[pos + N] = x;
    }
    inline const float* Head() const { return buf + pos; }   /* newest first */
    void Reset() { for (float& v : buf) v = 0.0f; pos = 0; }
};

/** One amp channel's state. */
class AmpChannel
{
  public:
    static constexpr int kOver = 2;

    void Reset();
    /** Settle the clippers at their resting point (after Reset). */
    void Prime(const struct AmpShared& s);
    /** @p n samples in place, with the shared per-block settings @p s. */
    void Process(float* x, size_t n, const struct AmpShared& s);

  private:
    FirLine<kHbTaps>   up_;      /* input, at the sample rate            */
    FirLine<kHbTaps>   even_;    /* oversampled output, even samples     */
    FirLine<16>        odd_;     /* oversampled output, odd samples      */
    double ts_[3] = {0, 0, 0};                 /* tone stack state        */
    float  lp_bright_ = 0, hp_pre_ = 0, hp_c1_ = 0, hp_c2_ = 0, lp_post_ = 0;
    float  hp_out_ = 0, lp_pres_ = 0, sag_ = 0;
    float  lp_m1_ = 0, lp_m2_ = 0;             /* valve input capacitance */
    float  ax_[4] = {}, af_[4] = {};          /* anti-aliased clipper memory */
};

/** Everything the two channels share, worked out once per block. */
struct AmpShared
{
    const float* hb = nullptr;         /* half-band filter, kHbTaps odd taps */
    ToneCoefs tone;
    bool  stack_first = true;
    float in_gain = 1, drive = 1, drive_step = 0;
    float bias1 = 0, bias2 = 0, bias3 = 0, off1 = 0, off2 = 0, off3 = 0;
    float g23 = 1, stack_makeup = 1;
    float a_bright = 0, k_bright = 0, a_pre = 0, a_couple = 0, a_post = 0, a_miller = 0;
    float pa_gain = 1, knee = 0, sag = 0, a_sag_up = 0, a_sag_dn = 0;
    float a_out_hp = 0, a_pres = 0, k_pres = 0, out_trim = 1;
};

/** Cab: 48 k -> 24 k, convolve, 24 k -> 48 k. */
class CabChannel
{
  public:
    void Reset();
    void Process(float* x, size_t n, const float* ir, const float* hb);

  private:
    FirLine<2 * kHbTaps> dec_;    /* input, at the sample rate  */
    FirLine<kCabTaps>    conv_;   /* at half rate               */
    FirLine<kHbTaps>     int_;    /* cab output, at half rate   */
    bool  odd_ = false;
    float held_ = 0.0f;
};

/** Room: stereo early reflections into a short diffuse tail. */
class Room
{
  public:
    static constexpr int    kLine = 4096;                 /* 85 ms */
    static constexpr size_t kMemFloats = 5 * kLine;

    void Init(float sr, float* mem);
    void SetSize(int size);
    /** Empties the room a slice per call to Process (a few blocks), so the
     *  audio interrupt never has to clear all of it at once. Silent until
     *  done. */
    void Clear();
    bool Clearing() const { return clear_pos_ < kMemFloats; }
    /** Adds the room to l/r in place. @p amount 0..1. */
    void Process(float* l, float* r, size_t n, float amount);

  private:
    float  sr_ = 48000.0f;
    float* er_ = nullptr;
    float* fdn_[4] = {};
    int    w_ = 0;
    int    tap_l_[6] = {}, tap_r_[6] = {};
    int    len_[4] = {1, 1, 1, 1};
    float  g_[4] = {}, damp_[4] = {}, damp_a_ = 0.5f;
    float  er_lp_l_ = 0, er_lp_r_ = 0, er_a_ = 0.5f, in_hp_ = 0, in_hp_a_ = 0;
    float  amt_ = 0.0f;
    size_t clear_pos_ = kMemFloats;
    static constexpr size_t kClearSlice = 4096;   /* floats per block */
};

/* ── Engine ────────────────────────────────────────────────────────── */

class Engine
{
  public:
    static constexpr size_t kMaxBlock  = 96;
    /** Floats of memory the caller provides (room delays + the nine cab
     *  IRs). May be external RAM, and uninitialised. */
    static constexpr size_t kMemFloats = Room::kMemFloats + kAmpCount * kCabCount * kCabTaps;

    /** Builds the filters and the nine built-in cabs. */
    void Init(float sample_rate, float* mem);

    /** Replace the IR for an amp / slot (kCabTaps floats, copied). Call
     *  before audio starts, or expect a brief mismatch while it copies. */
    void SetCabIr(int amp, int cab, const float* taps);

    /** Latest parameters; once per block, audio thread. */
    void Set(const Params& p);

    /** @p n <= kMaxBlock. In and out may be the same buffers. */
    void Process(const float* in_l, const float* in_r, float* out_l, float* out_r, size_t n);

    /* Meters (peak, 0..1+, with decay). */
    float InputPeak()  const { return in_peak_; }    /* after the input gain */
    float OutputPeak() const { return out_peak_; }

    /** Samples of delay through the engine (amp + cab), for tests. */
    static constexpr int kLatencyAmp = 2 * kHbCenter;          /* up + down    */
    static constexpr int kLatencyCab = 2 * kHbCenter + 2 * kHbCenter;

  private:
    void ApplySelection();
    void UpdateShared(size_t n);

    float  sr_ = 48000.0f;
    Params p_;
    Params live_;                 /* the selection actually sounding */
    bool   first_ = true;

    float  hb_[kHbTaps];
    float  ir_[kCabTaps];         /* active IR, in fast memory */
    float* ir_table_ = nullptr;

    AmpShared  shared_;
    AmpChannel amp_[2];
    CabChannel cab_[2];
    Room       room_;

    float tone_b_ = -1, tone_m_ = -1, tone_t_ = -1;
    float drive_now_ = 1.0f;
    float level_now_ = 0.0f, in_gain_now_ = 1.0f, room_now_ = 0.0f;
    float fade_ = 0.0f;           /* 0 = muted, 1 = open */
    bool  switching_ = false;
    float in_peak_ = 0.0f, out_peak_ = 0.0f;
};

} // namespace rackstack
