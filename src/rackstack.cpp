/**
 * rackstack.cpp — Rackstack: a stereo guitar amp, speaker cabinet and room
 * for the Hermetic Modular Alchemy Lab (V2), after the layout of a
 * three-amp amp-and-cab pedal.
 *
 *   J1 / J2 in ──> input gain ──> AMP ──> CAB ──> ROOM ──> level ──> J9 / J10
 *
 * Layout, three rows:
 *
 *            LEFT          BUTTON              RIGHT        CV in
 *   Row 1    [P1] Drive    B1  amp             [P2] Level   J3 > Drive   J4 > Level
 *   Row 2    [P3] Bass     B2  cab             [P4] Middle  J5 > Bass    J6 > Middle
 *   Row 3    [P5] Treble   B3  room size       [P6] Room    J7 > Treble  J8 > Room
 *
 *   Tap B1 / B2 / B3        next amp / cab / room size (the button's colour
 *                           shows which; the row's rings show it for a moment)
 *   Hold B1, press B2       bypass on / off (all buttons go dim)
 *   Hold B2 for 2 s         tuner (B1 next tuner mode, B2 mute, B3 leave)
 *   Hold B2 + B3 for 2 s    Settings menu
 *
 * Amps: Round (American clean, tone stack first), Chime (British class A,
 * top-boost stack), Punch (British plexi). Each has three cabs, built in or
 * loaded from the SD card just after power-on (RACKSTACK/ROUND1.WAV ...
 * PUNCH3.WAV).
 *
 * If it crashes, the next boot is safe mode (crashlog.h); if the audio runs
 * out of CPU, the overload guard drops to one amp, then to bypass.
 *
 * Built on the Alchemy SDK framework: Pager, Settings, Presets, HostLink.
 * The audio engine (rack_dsp.{h,cpp}) and the tuner (tuner.{h,cpp}, from
 * Athanor) have no SDK dependency.
 */

#include <cmath>
#include <cstdio>
#include <cstring>

#include "daisy_seed.h"
#include "ff.h"
#include "alchemy/hw/alchemy_lab.h"
#include "alchemy/version.h"
#include "alchemy/host_link/diagnostics.h"
#include "alchemy/storage/fs_extension.h"
#include "alchemy/host_link/host.h"
#include "alchemy/storage/sd_card.h"
#include "alchemy/surface/button_bank.h"
#include "alchemy/surface/control_loop.h"
#include "alchemy/surface/cv_source.h"
#include "alchemy/surface/jack.h"
#include "alchemy/surface/page.h"
#include "alchemy/surface/pager.h"
#include "alchemy/surface/presets.h"
#include "alchemy/surface/settings.h"
#include "alchemy/surface/virtual_button.h"
#include "alchemy/surface/virtual_knob.h"

#include "crashlog.h"
#include "rack_dsp.h"
#include "tuner.h"

#ifndef RACKSTACK_VERSION
#define RACKSTACK_VERSION "0.0.0"
#endif
#ifndef RACKSTACK_GIT_HASH
#define RACKSTACK_GIT_HASH "dev"
#endif

using namespace alchemy;
using Rgb = LedPanel::Rgb;

/* ═════════════════════════════════════════════════════════════════════════
 *  Look
 * ═════════════════════════════════════════════════════════════════════════ */

static constexpr Rgb kWhite = {0xFF, 0xFF, 0xFF};
static constexpr Rgb kDim   = {0x14, 0x14, 0x14};
static constexpr Rgb kRed   = {0xFF, 0x00, 0x00};

/* One colour per amp: B1 wears it, and so do the Drive and Level rings. */
static constexpr Rgb kAmpColor[rackstack::kAmpCount] = {
    {0xFF, 0x60, 0x00},   /* Round: warm orange */
    {0x00, 0xD0, 0x60},   /* Chime: green       */
    {0xFF, 0x00, 0x30},   /* Punch: red         */
};
/* Cab A / B / C, room small / medium / large: three shades. */
static constexpr Rgb kCabColor[rackstack::kCabCount] = {
    {0x00, 0x80, 0xFF}, {0x60, 0x40, 0xFF}, {0xC0, 0x00, 0xFF}};
static constexpr Rgb kRoomColor[rackstack::kRoomCount] = {
    {0x80, 0xFF, 0xFF}, {0x00, 0xC0, 0xC0}, {0x00, 0x60, 0x80}};
static constexpr Rgb kToneColor = {0xFF, 0xD0, 0x80};
static constexpr Rgb kRoomKnob  = {0x40, 0xE0, 0xE0};

/* ═════════════════════════════════════════════════════════════════════════
 *  Knobs (one page)
 * ═════════════════════════════════════════════════════════════════════════ */

enum : uint8_t { kRowAmp = 0, kRowCab, kRowRoom, kNumRows };

static VirtualKnob k_drive = VirtualKnob(kPotTopLeft, "Drive")
    .Linear(0.f, 100.f).Unit("%").Ident("amp.drive").Ring(Level(kWhite));
static VirtualKnob k_level = VirtualKnob(kPotTopRight, "Level")
    .Linear(0.f, 100.f).Unit("%").Ident("out.level").Ring(Level(kWhite));
static VirtualKnob k_bass = VirtualKnob(kPotMiddleLeft, "Bass")
    .Linear(0.f, 10.f).Ident("tone.bass").Ring(Level(kToneColor));
static VirtualKnob k_middle = VirtualKnob(kPotMiddleRight, "Middle")
    .Linear(0.f, 10.f).Ident("tone.middle").Ring(Level(kToneColor));
static VirtualKnob k_treble = VirtualKnob(kPotBottomLeft, "Treble")
    .Linear(0.f, 10.f).Ident("tone.treble").Ring(Level(kToneColor));
static VirtualKnob k_room = VirtualKnob(kPotBottomRight, "Room")
    .Linear(0.f, 100.f).Unit("%").Ident("room.level").Ring(Level(kRoomKnob));

static Page page_main = Page(0).Name("Rackstack").Color("#ffffff")
    .Knobs(k_drive, k_level, k_bass, k_middle, k_treble, k_room);

/* Amp, cab and room size: host-only button state, so presets keep them and
 * the web editor can set them. */
static const char* const kAmpNames[rackstack::kAmpCount]   = {"Round", "Chime", "Punch"};
static const char* const kCabNames[rackstack::kCabCount]   = {"Cab A", "Cab B", "Cab C"};
static const char* const kRoomNames[rackstack::kRoomCount] = {"Small", "Medium", "Large"};

static VirtualButton b_amp  = VirtualButton("amp.model", "Amp").Selector(kAmpNames);
static VirtualButton b_cab  = VirtualButton("cab.slot", "Cab").Selector(kCabNames);
static VirtualButton b_room = VirtualButton("room.size", "Room Size").Selector(kRoomNames).Default(1);

/* ═════════════════════════════════════════════════════════════════════════
 *  Hardware and framework
 * ═════════════════════════════════════════════════════════════════════════ */

static AlchemyLab  hw;
static ControlLoop loop(hw);
static Pager       pager(1, kNumPots);
/* 16 preset slots of state: kept out of the small fast RAM. */
static Presets __attribute__((section(".axi_bss"))) presets(hw.seed.qspi);
static Settings    settings(hw, &pager);
static ButtonBank  buttons;

static alchemy::SdCard       sd_card;
static hostlink::FsExtension fs_ext(sd_card);
static hostlink::Diagnostics debug;
static hostlink::Host        host(presets, "rackstack", "Rackstack", RACKSTACK_VERSION, RACKSTACK_GIT_HASH);
static hostlink::Gauge<float> g_cpu("cpu.load", "CPU load");
static hostlink::Gauge<float> g_in("in.peak", "Input peak");
static hostlink::Gauge<uint32_t> g_irs("cab.irs", "Cab IRs from SD");

static rackstack::Engine engine;
static float DSY_SDRAM_BSS engine_mem[rackstack::Engine::kMemFloats];

static athanor::Tuner tuner;
static float DSY_SDRAM_BSS tuner_mem[athanor::Tuner::kMemFloats];

/* ═════════════════════════════════════════════════════════════════════════
 *  CV: J3..J8 move the six knobs, each through its own depth
 *
 *  A depth is a Settings control (-1..+1), so it is saved, shown in the
 *  Settings menu and editable in the web editor. At full depth 0..+5 V
 *  sweeps the knob's whole travel from wherever it is set.
 * ═════════════════════════════════════════════════════════════════════════ */

class KnobCv : public CvSource
{
  public:
    float DeltaAtPage(uint8_t page, uint8_t pot) const override
    {
        return (page == 0u && pot < kNumPots) ? delta_[pot] : 0.0f;
    }

    void Update(const float* /*cv*/, uint32_t /*t_ms*/) override
    {
        for (uint8_t j = 0; j < kNumPots; j++)
        {
            float v = hw.cv_jacks[j].Volts();
            if (v > -0.05f && v < 0.05f) v = 0.0f;           /* unpatched jack */
            v = v < -5.5f ? -5.5f : (v > 5.5f ? 5.5f : v);
            delta_[j] = depth[j].Value() * v * 0.2f;
        }
    }

    BipolarHandle depth[kNumPots];

  private:
    volatile float delta_[kNumPots] = {};
};
static KnobCv knob_cv;

static const char* const kDepthIdent[kNumPots] = {
    "cv.drive", "cv.level", "cv.bass", "cv.middle", "cv.treble", "cv.room"};
static const char* const kDepthName[kNumPots] = {
    "J3 > Drive", "J4 > Level", "J5 > Bass", "J6 > Middle", "J7 > Treble", "J8 > Room"};

static constexpr Jack kJacks[10] = {
    Jack("j1",  "Audio In L",  JackSig::AudioIn),
    Jack("j2",  "Audio In R",  JackSig::AudioIn),
    Jack("j3",  "Drive CV",    JackSig::CvBi),
    Jack("j4",  "Level CV",    JackSig::CvBi),
    Jack("j5",  "Bass CV",     JackSig::CvBi),
    Jack("j6",  "Middle CV",   JackSig::CvBi),
    Jack("j7",  "Treble CV",   JackSig::CvBi),
    Jack("j8",  "Room CV",     JackSig::CvBi),
    Jack("j9",  "Audio Out L", JackSig::AudioOut),
    Jack("j10", "Audio Out R", JackSig::AudioOut),
};

/* ═════════════════════════════════════════════════════════════════════════
 *  Settings
 *
 *  Page 1 (Setup):  P1 brightness   P2 tuner mode
 *                   P3/P4 presets   P5 input        P6 stages
 *  Page 2 (Input):  P1 input gain   P2 cab source
 *  Page 3 (CV):     the six CV depths, laid out like the knobs
 * ═════════════════════════════════════════════════════════════════════════ */

static const char* const kTunerNames[athanor::Tuner::kNumModes] = {"C octaves", "Chromatic", "Guitar"};
static const char* const kInputNames[rackstack::kInputCount] = {"Stereo", "Mono (L)", "Sum L+R"};
static const char* const kStageNames[rackstack::kStageCount] = {"Amp + Cab", "Amp only", "Cab only"};
static const char* const kGainNames[6] = {"0 dB", "+6 dB", "+12 dB", "+18 dB", "+24 dB", "+30 dB"};
static const char* const kCabSource[2] = {"Built-in", "SD card"};

static SelectorHandle s_tuner_mode;
static SelectorHandle s_input;
static SelectorHandle s_stage;
static SelectorHandle s_gain;
static SelectorHandle s_cab_source;

static void DeclareSettings()
{
    settings.UseBrightness();                       /* P1 */
    settings.UsePresets(presets);                   /* P3 slot, P4 save / load */
    s_tuner_mode = settings.Page(0).Pot(kPotTopRight).Selector(kTunerNames)
        .Default(athanor::Tuner::kGuitar).Ident("tuner.mode").Name("Tuner mode")
        .Help("Guitar: one ring per string. Chromatic: note, cents, octave. "
              "C octaves: one ring per octave of C.");
    s_input = settings.Page(0).Pot(kPotBottomLeft).Selector(kInputNames)
        .Default(rackstack::kInStereo).Ident("in.mode").Name("Input")
        .Help("Stereo: J1 and J2 each through their own amp. Mono (L): J1 only, "
              "one amp, the same sound on both outputs. Sum: J1 + J2 into one amp.");
    s_stage = settings.Page(0).Pot(kPotBottomRight).Selector(kStageNames)
        .Default(rackstack::kStageAmpCab).Ident("stages").Name("Stages")
        .Help("Amp only: for a real cab or your own IR loader. Cab only: for an "
              "amp or preamp you already have.");
    settings.Page(0).Name("Setup");

    s_gain = settings.Page(1).Pot(kPotTopLeft).Selector(kGainNames)
        .Default(1).Ident("in.gain").Name("Input gain")
        .Help("Brings a guitar or line source up to the level the amps expect. "
              "Raise it until the Drive ring's input pip flickers on your hardest "
              "playing; red means the input is clipping.");
    s_cab_source = settings.Page(1).Pot(kPotTopRight).Selector(kCabSource)
        .Default(1).Ident("cab.source").Name("Cabs")
        .Help("SD card: use RACKSTACK/ROUND1.WAV ... PUNCH3.WAV where present "
              "(read at power-on), built-in cabs for the rest.");
    settings.Page(1).Name("Input");

    for (uint8_t p = 0; p < kNumPots; p++)
        knob_cv.depth[p] = settings.Page(2).Pot(p).Bipolar().Default(1.0f)
            .Color(kWhite).CenterColor(kDim)
            .Ident(kDepthIdent[p]).Name(kDepthName[p]);
    settings.Page(2).Name("CV depth");
}

/* ═════════════════════════════════════════════════════════════════════════
 *  Cab IRs from the SD card
 * ═════════════════════════════════════════════════════════════════════════ */

static constexpr size_t kWavReadBytes = 96u * 1024u;   /* plenty for 21 ms at any rate */
alignas(32) ALCHEMY_SDMMC_BSS static FIL     s_ir_fil;
alignas(32) ALCHEMY_SDMMC_BSS static uint8_t s_ir_buf[kWavReadBytes];
static float DSY_SDRAM_BSS sd_irs[rackstack::kAmpCount * rackstack::kCabCount][rackstack::kCabTaps];
static bool sd_ir_ok[rackstack::kAmpCount * rackstack::kCabCount] = {};
static bool sd_irs_loaded = false;

static const char* const kIrFile[rackstack::kAmpCount] = {"ROUND", "CHIME", "PUNCH"};

static uint32_t LoadSdIrs()
{
    uint32_t found = 0;
    SdCard::BusyGuard busy(sd_card);
    if (!sd_card.EnsureMounted(daisy::System::GetNow())) return 0;
    for (int a = 0; a < rackstack::kAmpCount; a++)
        for (int c = 0; c < rackstack::kCabCount; c++)
        {
            char path[32];
            std::snprintf(path, sizeof(path), "0:/RACKSTACK/%s%d.WAV", kIrFile[a], c + 1);
            std::memset(&s_ir_fil, 0, sizeof(s_ir_fil));
            if (f_open(&s_ir_fil, path, FA_READ) != FR_OK) continue;
            UINT got = 0;
            const FRESULT fr = f_read(&s_ir_fil, s_ir_buf, sizeof(s_ir_buf), &got);
            f_close(&s_ir_fil);
            const int slot = a * rackstack::kCabCount + c;
            if (fr == FR_OK && rackstack::LoadWavIr(s_ir_buf, got, sd_irs[slot]))
            {
                sd_ir_ok[slot] = true;
                found++;
                debug.Info("Cab IR loaded: %s", path + 3);
            }
            else
            {
                debug.Warn("Cab IR not usable (needs PCM or float WAV): %s", path + 3);
            }
        }
    return found;
}

/** Puts either the SD cab or the built-in one into each slot. */
static void ApplyCabSource(bool use_sd)
{
    float tmp[rackstack::kCabTaps];
    for (int a = 0; a < rackstack::kAmpCount; a++)
        for (int c = 0; c < rackstack::kCabCount; c++)
        {
            const int slot = a * rackstack::kCabCount + c;
            if (use_sd && sd_ir_ok[slot]) engine.SetCabIr(a, c, sd_irs[slot]);
            else { rackstack::SynthCab(a, c, tmp); engine.SetCabIr(a, c, tmp); }
        }
}

/* ═════════════════════════════════════════════════════════════════════════
 *  Audio
 * ═════════════════════════════════════════════════════════════════════════ */

static volatile bool    bypass      = false;
static volatile bool    tuner_on    = false;
static volatile bool    tuner_mute  = false;
static volatile uint8_t input_mode  = rackstack::kInStereo;
static volatile uint8_t stage_mode  = rackstack::kStageAmpCab;
static volatile float   in_gain_db  = 6.0f;
static volatile float   in_peak     = 0.0f;   /* for the Drive ring  */
static volatile float   out_peak    = 0.0f;   /* for the Level ring  */
static volatile bool    in_clip     = false;  /* converter overload  */

static uint32_t cpu_ticks_max   = 0;
static float    ticks_per_block = 1.0f;
static float    mute_gain       = 1.0f;

/* Overload guard. If the audio callback runs past 90% of its time for 8
 * blocks in a row, Rackstack sheds work instead of locking up: first one
 * amp and one cab instead of two (mono), then the amp and cab altogether
 * (bypass). It stays that way until power-off; the buttons blink amber and
 * the web programmer's Device console says so. */
static volatile uint8_t overload    = 0;   /* 0 none, 1 mono, 2 bypass */
static uint32_t         over_blocks = 0;
static uint32_t         over_limit  = 0xFFFFFFFFu;

static void AudioCallback(daisy::AudioHandle::InputBuffer  in,
                          daisy::AudioHandle::OutputBuffer out,
                          size_t                           n)
{
    const uint32_t t0 = daisy::System::GetTick();
    rackstack::crash::Mark(rackstack::crash::kAudioEnter);

    rackstack::Params p;
    p.amp       = b_amp.Zone();
    p.cab       = b_cab.Zone();
    p.room_size = b_room.Zone();
    p.drive     = k_drive.Norm();
    p.level     = k_level.Norm();
    p.bass      = k_bass.Norm();
    p.middle    = k_middle.Norm();
    p.treble    = k_treble.Norm();
    p.room      = k_room.Norm();
    p.input_gain_db = in_gain_db;
    p.input     = input_mode;
    p.stage     = stage_mode;
    p.bypass    = bypass || overload >= 2u;
    if (overload >= 1u && p.input == rackstack::kInStereo) p.input = rackstack::kInMonoLeft;
    engine.Set(p);

    if (tuner_on) tuner.Push(in[0], in[1], n);

    rackstack::crash::Mark(rackstack::crash::kAudioEngine);
    for (size_t done = 0; done < n;)
    {
        const size_t m = (n - done > rackstack::Engine::kMaxBlock) ? rackstack::Engine::kMaxBlock : n - done;
        engine.Process(in[0] + done, in[1] + done, out[0] + done, out[1] + done, m);
        done += m;
    }

    /* Tuner mute: a 5 ms fade, so muting never clicks. */
    const float want = (tuner_on && tuner_mute) ? 0.0f : 1.0f;
    if (want != mute_gain || want < 1.0f)
    {
        const float step = 1.0f / (0.005f * hw.SampleRate());
        for (size_t i = 0; i < n; i++)
        {
            mute_gain += (want > mute_gain) ? step : -step;
            mute_gain = mute_gain < 0.0f ? 0.0f : (mute_gain > 1.0f ? 1.0f : mute_gain);
            out[0][i] *= mute_gain;
            out[1][i] *= mute_gain;
        }
    }

    bool clip = false;
    for (size_t i = 0; i < n; i++)
        if (std::fabs(in[0][i]) > 0.98f || std::fabs(in[1][i]) > 0.98f) { clip = true; break; }
    if (clip) in_clip = true;
    in_peak  = engine.InputPeak();
    out_peak = engine.OutputPeak();

    const uint32_t dt = daisy::System::GetTick() - t0;
    if (dt > cpu_ticks_max) cpu_ticks_max = dt;
    if (dt > over_limit)
    {
        if (++over_blocks >= 8u && overload < 2u) { overload = overload + 1u; over_blocks = 0; }
    }
    else over_blocks = 0;
    rackstack::crash::Mark(rackstack::crash::kAudioDone);
}

/* ═════════════════════════════════════════════════════════════════════════
 *  Buttons
 *
 *  Taps act on release, and only when no other button was pressed in the
 *  meantime (so B2 + B3 for the Settings menu never changes the cab or the
 *  room). Hold B1 and press B2 for bypass. B2 alone for two seconds: tuner.
 * ═════════════════════════════════════════════════════════════════════════ */

static constexpr uint32_t kTapMaxMs     = 600u;
static constexpr uint32_t kTunerHoldMs  = 2000u;
static constexpr uint32_t kShowMs       = 1200u;

struct Btn { bool down = false; bool used = false; uint32_t since = 0; };
static Btn      btn[kNumRows];
static uint32_t now_ms = 0;

static int8_t   show_row = -1;     /* row whose rings show its selection */
static uint32_t show_ms  = 0;

static void ShowRow(uint8_t row) { show_row = static_cast<int8_t>(row); show_ms = now_ms; }

static void Cycle(VirtualButton& b, uint8_t count, uint8_t row)
{
    buttons.SetZone(b, static_cast<uint8_t>((b.Zone() + 1u) % count));
    ShowRow(row);
}

static void SetTuner(bool on)
{
    if (on == tuner_on) return;
    if (on)
    {
        tuner.SetMode(static_cast<athanor::Tuner::Mode>(s_tuner_mode.Value() % athanor::Tuner::kNumModes));
        tuner_mute = false;
    }
    tuner_on = on;
}

static void OnTap(uint8_t b)
{
    if (tuner_on)
    {
        if (b == kRowAmp)
        {
            /* Next tuner mode, saved through Settings. */
            const uint8_t next = static_cast<uint8_t>((s_tuner_mode.Value() + 1u) % athanor::Tuner::kNumModes);
            static uint16_t offset = 0xFFFF;
            if (offset == 0xFFFF)
            {
                uint16_t at = 0;
                for (uint8_t pg = 0; pg < settings.NumPages(); pg++)
                    for (uint8_t p = 0; p < kNumPots; p++)
                    {
                        if (pg == 0u && p == kPotTopRight) offset = at;
                        at = static_cast<uint16_t>(at + Settings::PersistedBytesFor(settings.KindAt(pg, p)));
                    }
            }
            settings.SetSerializedField(offset, &next, 1u, loop.Phys());
            tuner.SetMode(static_cast<athanor::Tuner::Mode>(next));
        }
        else if (b == kRowCab) tuner_mute = !tuner_mute;
        else                   SetTuner(false);
        return;
    }
    if (bypass) { bypass = false; return; }     /* any tap brings the amp back */
    switch (b)
    {
        case kRowAmp:  Cycle(b_amp,  rackstack::kAmpCount,  kRowAmp);  break;
        case kRowCab:  Cycle(b_cab,  rackstack::kCabCount,  kRowCab);  break;
        default:       Cycle(b_room, rackstack::kRoomCount, kRowRoom); break;
    }
}

static uint32_t boot_ms = 0;
static bool     healthy = false;

static void OnPoll(uint32_t t_ms)
{
    now_ms = t_ms;
    if (!healthy && t_ms - boot_ms > 5000u)
    {
        healthy = true;
        rackstack::crash::Mark(rackstack::crash::kRunning);
    }
    const bool menu = settings.IsActive();

    for (uint8_t i = 0; i < kNumRows; i++)
    {
        const bool d = hw.buttons[i].Pressed();
        Btn& b = btn[i];
        if (d && !b.down)
        {
            b.down = true;
            b.since = t_ms;
            b.used = menu;
            /* A second button: everything held becomes a combo. */
            for (uint8_t k = 0; k < kNumRows; k++)
                if (k != i && btn[k].down)
                {
                    if (!btn[k].used && !menu && !tuner_on && k == kRowAmp && i == kRowCab)
                        bypass = !bypass;
                    btn[k].used = true;
                    b.used = true;
                }
        }
        else if (!d && b.down)
        {
            b.down = false;
            if (!b.used && !menu && (t_ms - b.since) < kTapMaxMs) OnTap(i);
        }
        if (b.down && menu) b.used = true;
    }

    /* B2 alone, held: tuner on / off. */
    Btn& b2 = btn[kRowCab];
    if (b2.down && !b2.used && !menu && (t_ms - b2.since) >= kTunerHoldMs)
    {
        b2.used = true;
        SetTuner(!tuner_on);
    }

    if (tuner_on) tuner.Poll();
}

/* ═════════════════════════════════════════════════════════════════════════
 *  Frame: settings into the engine, autosave, diagnostics
 * ═════════════════════════════════════════════════════════════════════════ */

/* The live state is kept in preset slot 3 (index 2; Blas uses 1, Athanor 2):
 * a few seconds after the last change it is written back, so the module
 * powers up as you left it. */
static constexpr uint8_t  kStateSlot       = 2u;
static constexpr uint32_t kAutosaveQuietMs = 3000u;
static uint32_t state_hash  = 0;
static uint32_t saved_hash  = 0;
static uint32_t state_since = 0;
static bool     autosave_ok = false;
static uint8_t  hash_buf[512];

static uint32_t LiveHash()
{
    const size_t len = presets.SerializeLive(hash_buf, sizeof(hash_buf));
    uint32_t h = 2166136261u;
    for (size_t i = 0; i < len; i++) { h ^= hash_buf[i]; h *= 16777619u; }
    return h ^ static_cast<uint32_t>(len);
}

static void Autosave(uint32_t t_ms)
{
    static uint32_t last_check = 0;
    if (!autosave_ok || t_ms - last_check < 250u) return;
    last_check = t_ms;

    const uint32_t h = LiveHash();
    if (h != state_hash) { state_hash = h; state_since = t_ms; return; }
    if (h == saved_hash) return;
    for (const Btn& b : btn) if (b.down) return;
    if (t_ms - state_since < kAutosaveQuietMs) return;
    /* The preset area is shared with other Alchemy firmwares: never write
     * over another firmware's preset. Saving a Rackstack preset into this
     * slot from the Settings menu adopts it. */
    const Presets::SlotInfo info = presets.InfoFor(kStateSlot);
    if (info.valid && !info.schema_match) return;
    if (presets.Save(kStateSlot)) saved_hash = h;
    else                          autosave_ok = false;
}

static uint8_t cab_source_applied = 0xFF;

static void OnFrame()
{
    /* Cabs from the card: once the audio is running, as Athanor uses it. */
    if (!sd_irs_loaded && now_ms - boot_ms > 400u)
    {
        rackstack::crash::Mark(rackstack::crash::kSdIrs);
        const uint32_t found = LoadSdIrs();
        sd_irs_loaded = true;
        g_irs.Set(found);
        if (found == 0u) debug.Info("No cab IRs on the SD card (RACKSTACK/ROUND1.WAV ...): built-in cabs");
        rackstack::crash::Mark(healthy ? (uint32_t)rackstack::crash::kRunning : (uint32_t)rackstack::crash::kSdIrsDone);
    }

    static uint8_t overload_told = 0;
    if (overload != overload_told)
    {
        overload_told = overload;
        if (overload == 1u) debug.Warn("CPU overload: running one amp and cab (mono) until power-off");
        else                debug.Error("CPU overload: amp and cab bypassed until power-off");
    }

    input_mode = s_input.Value();
    stage_mode = s_stage.Value();
    in_gain_db = 6.0f * static_cast<float>(s_gain.Value());

    const uint8_t src = s_cab_source.Value();
    if (src != cab_source_applied && sd_irs_loaded)
    {
        cab_source_applied = src;
        ApplyCabSource(src == 1u);
    }

    Autosave(now_ms);

    static uint32_t last_diag = 0;
    if (now_ms - last_diag >= 250u)
    {
        last_diag = now_ms;
        const uint32_t worst = cpu_ticks_max;
        cpu_ticks_max = 0;
        g_cpu.Set(100.0f * static_cast<float>(worst) / ticks_per_block);
        g_in.Set(in_peak);
    }
}

/* ═════════════════════════════════════════════════════════════════════════
 *  LEDs
 * ═════════════════════════════════════════════════════════════════════════ */

static inline float HourAt(const ArcGeometry& g, float pos)
{
    float hour = g.start_hour + g.step_hours * static_cast<float>(g.arc_leds - 1u) * pos;
    while (hour >= 12.0f) hour -= 12.0f;
    while (hour < 0.0f)   hour += 12.0f;
    return hour;
}

/* Drive ring: a pip at the input level (after the input gain), red when the
 * converter itself is clipping. Level ring: a pip at the output level. */
static void DrawInPeak(LedPanel& panel, uint8_t pot, const ArcGeometry& geo,
                       float /*norm*/, uint32_t t_ms, void* /*ctx*/)
{
    static uint32_t clip_ms = 0;
    if (in_clip) { in_clip = false; clip_ms = t_ms; }
    const bool  red = (t_ms - clip_ms) < 300u;
    const float pk  = in_peak;
    if (pk < 0.02f && !red) return;
    const float pos = red ? 1.0f : (pk > 1.0f ? 1.0f : pk);
    panel.SetRingByHour(pot, HourAt(geo, pos), panel.ScaleGlobal(red ? kRed : kWhite));
}

static void DrawOutPeak(LedPanel& panel, uint8_t pot, const ArcGeometry& geo,
                        float /*norm*/, uint32_t /*t_ms*/, void* /*ctx*/)
{
    const float pk = out_peak;
    if (pk < 0.02f) return;
    const float pos = pk > 1.0f ? 1.0f : pk;
    panel.SetRingByHour(pot, HourAt(geo, pos), panel.ScaleGlobal(pk > 0.95f ? kRed : kWhite));
}

/** A row's selection as zones around a ring: lit = selected. */
static void DrawZones(uint8_t pot, uint8_t zone, uint8_t zones, Rgb c)
{
    const ArcGeometry& geo = hw.Arc();
    hw.leds.ClearRing(pot);
    const uint8_t per = static_cast<uint8_t>(geo.arc_leds / zones);
    for (uint8_t z = 0; z < zones; z++)
    {
        const Rgb col = (z == zone) ? c : LedPanel::Scale(kWhite, 0.08f);
        for (uint8_t k = 0; k + 1u < per; k++)
        {
            float hour = geo.start_hour + geo.step_hours * static_cast<float>(z * per + k);
            while (hour >= 12.0f) hour -= 12.0f;
            while (hour < 0.0f)   hour += 12.0f;
            hw.leds.SetRingByHour(pot, hour, hw.leds.ScaleGlobal(col));
        }
    }
}

/* ── Tuner rings (from Athanor) ────────────────────────────────────────── */
static constexpr uint8_t kBandOfPot[6] = {0, 3, 1, 4, 2, 5};   /* left column low, right high */
static constexpr Rgb     kTunerLook[athanor::Tuner::kNumModes] = {
    {0x00, 0xC0, 0xFF},   /* C octaves: cyan    */
    {0xE0, 0x30, 0xFF},   /* chromatic: magenta */
    {0xFF, 0x90, 0x00},   /* guitar: amber      */
};

static inline float Clamp(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

/** Needle: noon is in tune, the ring spans -50..+50 cents. Green within 3
 *  cents (the whole ring glows), amber within 12, red beyond. */
static void DrawCents(LedPanel& p, uint8_t pot, const ArcGeometry& g, bool active, float cents, float level)
{
    const int last = (g.arc_leds > 1) ? (int)g.arc_leds - 1 : 1;
    const int mid  = last / 2;
    const float ac = std::fabs(cents);
    const Rgb   col = (ac < 3.0f) ? Rgb{0x00, 0xFF, 0x30} : (ac < 12.0f ? Rgb{0xFF, 0xB0, 0x00} : Rgb{0xFF, 0x10, 0x00});
    const float pos = (float)mid + Clamp(cents / 50.0f, -1.0f, 1.0f) * (float)mid;
    const int   lo  = (int)std::floor(pos);
    const float fr  = pos - (float)lo;
    for (int i = 0; i <= last; i++)
    {
        Rgb c{0, 0, 0};
        if (active)
        {
            float w = (i == lo) ? 1.0f - fr : ((i == lo + 1) ? fr : 0.0f);
            if (ac < 3.0f) w = (i == mid) ? 1.0f : 0.12f;
            c = LedPanel::Scale(col, w * level);
        }
        if (i == mid && c.r == 0 && c.g == 0 && c.b == 0) c = Rgb{0x10, 0x10, 0x10};
        p.SetRingByHour(pot, g.start_hour + (float)i * g.step_hours, p.ScaleGlobal(c));
    }
}

static void DrawTuner(LedPanel& p, uint8_t pot, const ArcGeometry& g)
{
    using athanor::Tuner;
    p.ClearRing(pot);
    const Tuner::Mode mode = tuner.GetMode();
    if (mode == Tuner::kGuitar)
    {
        const Tuner::Reading rd = tuner.Band(kBandOfPot[pot]);
        DrawCents(p, pot, g, rd.active, rd.cents, rd.level);
    }
    else if (mode == Tuner::kCOctaves)
    {
        const int  band = kBandOfPot[pot];
        const bool mine = (tuner.Fundamental() == band);
        const Tuner::Reading rd = tuner.Band(band);
        DrawCents(p, pot, g, mine, rd.cents, rd.level);
    }
    else if (mode == Tuner::kChromatic)
    {
        const int last = (g.arc_leds > 1) ? (int)g.arc_leds - 1 : 1;
        if (pot == 0)
        {
            static constexpr bool kSharp[12] = {false, true, false, true, false, false, true, false, true, false, true, false};
            const int  note   = tuner.NoteClass();
            const bool intune = std::fabs(tuner.NoteCents()) < 3.0f;
            for (int i = 0; i <= last; i++)
            {
                Rgb c{0, 0, 0};
                if (i < 12)
                {
                    c = kSharp[i] ? Rgb{0x00, 0x06, 0x1C} : Rgb{0x14, 0x14, 0x14};
                    if (i == note) c = intune ? Rgb{0x00, 0xFF, 0x30} : kWhite;
                }
                p.SetRingByHour(pot, g.start_hour + (float)i * g.step_hours, p.ScaleGlobal(c));
            }
        }
        else if (pot == 1)
            DrawCents(p, pot, g, tuner.HasNote(), tuner.NoteCents(), 1.0f);
        else if (pot == 2)
        {
            const int oct = tuner.HasNote() ? tuner.Octave() : 0;
            for (int i = 0; i <= last; i++)
                p.SetRingByHour(pot, g.start_hour + (float)i * g.step_hours,
                                p.ScaleGlobal(i < oct ? Rgb{0x00, 0x60, 0x80} : Rgb{0, 0, 0}));
        }
    }
}

static void OnRender(uint32_t t_ms)
{
    if (settings.IsActive()) return;

    if (tuner_on)
    {
        for (uint8_t p = 0; p < kNumPots; p++) DrawTuner(hw.leds, p, hw.Arc());
        const uint8_t mode = s_tuner_mode.Value() % athanor::Tuner::kNumModes;
        hw.leds.SetButtonPair(0, hw.leds.ScaleGlobal(LedPanel::Scale(kTunerLook[mode], 0.6f)));
        hw.leds.SetButtonPair(1, hw.leds.ScaleGlobal(tuner_mute ? kRed : kDim));
        hw.leds.SetButtonPair(2, hw.leds.ScaleGlobal(LedPanel::Scale(kWhite, 0.3f)));
        return;
    }

    if (overload != 0u && ((t_ms / 300u) & 1u))
    {
        for (uint8_t i = 0; i < 3; i++) hw.leds.SetButtonPair(i, hw.leds.ScaleGlobal(Rgb{0xFF, 0x90, 0x00}));
        return;
    }

    const Rgb amp_c  = kAmpColor[b_amp.Zone() % rackstack::kAmpCount];
    const Rgb cab_c  = kCabColor[b_cab.Zone() % rackstack::kCabCount];
    const Rgb room_c = kRoomColor[b_room.Zone() % rackstack::kRoomCount];
    const float k = bypass ? 0.06f : 0.8f;
    hw.leds.SetButtonPair(0, hw.leds.ScaleGlobal(LedPanel::Scale(amp_c, k)));
    hw.leds.SetButtonPair(1, hw.leds.ScaleGlobal(LedPanel::Scale(cab_c, k)));
    hw.leds.SetButtonPair(2, hw.leds.ScaleGlobal(LedPanel::Scale(room_c, k)));

    if (show_row >= 0 && (t_ms - show_ms) < kShowMs)
    {
        const uint8_t pot = static_cast<uint8_t>(2 * show_row);
        uint8_t zone, zones;
        Rgb c;
        if (show_row == kRowAmp)      { zone = b_amp.Zone();  zones = rackstack::kAmpCount;  c = amp_c; }
        else if (show_row == kRowCab) { zone = b_cab.Zone();  zones = rackstack::kCabCount;  c = cab_c; }
        else                          { zone = b_room.Zone(); zones = rackstack::kRoomCount; c = room_c; }
        DrawZones(pot, zone, zones, c);
        DrawZones(static_cast<uint8_t>(pot + 1u), zone, zones, c);
    }
}

/* ═════════════════════════════════════════════════════════════════════════
 *  Startup
 * ═════════════════════════════════════════════════════════════════════════ */

static void Seed(const VirtualKnob& k, float norm)
{
    pager.SetStored(0, k.Pot(), norm, loop.Phys());
}

/* ═════════════════════════════════════════════════════════════════════════
 *  Safe mode: the previous boot crashed. No audio. The rings show where it
 *  died, the web programmer's Device console prints it, and HostLink runs so
 *  the module can be reflashed without the B3 dance. The next power-on
 *  boots normally again.
 *
 *    Top left / middle left   stage reached (red, then orange past 13)
 *    Top right                fault kind: white hard, blue bus,
 *                             yellow usage, magenta memory
 *    Middle / bottom right    faulting address (binary)
 *    Bottom left              fault status bits
 * ═════════════════════════════════════════════════════════════════════════ */

static rackstack::crash::Record crash_snap;

static void DrawBits(uint8_t pot, uint32_t bits, uint8_t n, Rgb on, Rgb off)
{
    for (uint8_t i = 0; i < 13; i++)
    {
        const Rgb c = (i < n) ? (((bits >> i) & 1u) ? on : off) : Rgb{0, 0, 0};
        hw.leds.SetRingByHour(pot, 7.5f + 0.75f * (float)i, hw.leds.ScaleGlobal(c));
    }
}

static void DrawCount(uint8_t pot, uint32_t count, Rgb on)
{
    for (uint8_t i = 0; i < 13; i++)
        hw.leds.SetRingByHour(pot, 7.5f + 0.75f * (float)i,
                              hw.leds.ScaleGlobal(i < count ? on : Rgb{0x08, 0x08, 0x08}));
}

static void SafeRender(uint32_t t_ms)
{
    const uint32_t st = crash_snap.stage;
    DrawCount(kPotTopLeft, st > 13 ? 13 : st, Rgb{0xFF, 0x00, 0x00});
    DrawCount(kPotMiddleLeft, st > 13 ? st - 13 : 0, Rgb{0xFF, 0x80, 0x00});
    static constexpr Rgb kKind[5] = {{0x40, 0x40, 0x40}, {0xFF, 0xFF, 0xFF}, {0x00, 0x40, 0xFF},
                                     {0xFF, 0xFF, 0x00}, {0xFF, 0x00, 0xFF}};
    DrawCount(kPotTopRight, 13, kKind[crash_snap.kind < 5 ? crash_snap.kind : 0]);
    const uint32_t off = crash_snap.pc - 0x24000000u;
    DrawBits(kPotMiddleRight, off >> 1, 13, Rgb{0xFF, 0xFF, 0xFF}, Rgb{0x00, 0x00, 0x30});
    DrawBits(kPotBottomRight, off >> 14, 6, Rgb{0xFF, 0xFF, 0xFF}, Rgb{0x00, 0x00, 0x30});
    DrawBits(kPotBottomLeft, crash_snap.cfsr >> 8, 8, Rgb{0x00, 0xFF, 0x00}, Rgb{0x00, 0x20, 0x00});
    const Rgb b = ((t_ms / 400u) & 1u) ? Rgb{0xFF, 0x00, 0x00} : Rgb{0x20, 0x00, 0x00};
    for (uint8_t i = 0; i < 3; i++) hw.leds.SetButtonPair(i, hw.leds.ScaleGlobal(b));
}

static void SafeFrame()
{
    /* Repeat the report every 5 s, so it is there whenever the web
     * programmer connects. */
    static uint32_t last = 0;
    const uint32_t t = daisy::System::GetNow();
    if (last != 0u && t - last < 5000u) return;
    last = t;
    static const char* const kKindName[5] = {"unknown", "hard", "bus", "usage", "memory"};
    debug.Error("Previous boot crashed at stage %lu: %s fault, pc 0x%08lx, lr 0x%08lx, "
                "cfsr 0x%08lx, hfsr 0x%08lx, bfar 0x%08lx (%lu crashes). Power-cycle to start normally.",
                (unsigned long)crash_snap.stage, kKindName[crash_snap.kind < 5 ? crash_snap.kind : 0],
                (unsigned long)crash_snap.pc, (unsigned long)crash_snap.lr, (unsigned long)crash_snap.cfsr,
                (unsigned long)crash_snap.hfsr, (unsigned long)crash_snap.bfar, (unsigned long)crash_snap.count);
}

[[noreturn]] static void SafeMode()
{
    namespace crash = rackstack::crash;
    crash_snap.stage = crash::rec->stage;
    crash_snap.kind  = crash::rec->kind;
    crash_snap.pc    = crash::rec->pc;
    crash_snap.lr    = crash::rec->lr;
    crash_snap.cfsr  = crash::rec->cfsr;
    crash_snap.hfsr  = crash::rec->hfsr;
    crash_snap.bfar  = crash::rec->bfar;
    crash_snap.count = crash::rec->count;
    crash::Acknowledge();   /* the next power-on boots normally again */

    hw.Init();
    host.Extend(debug);
    presets.Init();
    loop.Use(host).OnFrame(SafeFrame).OnRender(SafeRender);
    for (;;) loop.Tick();
}

int main()
{
    namespace crash = rackstack::crash;
    if (crash::PreviousBootCrashed()) SafeMode();
    crash::Mark(crash::kMainStart);

    hw.Init();
    crash::Mark(crash::kHwInit);
    const float sr = hw.SampleRate();
    engine.Init(sr, engine_mem);
    crash::Mark(crash::kEngineInit);
    tuner.Init(sr, tuner_mem);
    crash::Mark(crash::kTunerInit);

    pager.SetPageColor(0, kWhite);
    k_drive.Overdraw(DrawInPeak);
    k_level.Overdraw(DrawOutPeak);
    DeclareSettings();
    crash::Mark(crash::kSettings);

    const rackstack::Params d;
    Seed(k_drive,  d.drive);
    Seed(k_level,  d.level);
    Seed(k_bass,   d.bass);
    Seed(k_middle, d.middle);
    Seed(k_treble, d.treble);
    Seed(k_room,   d.room);

    sd_card.Init();                     /* lazy: no disk I/O until the cabs load */
    host.Extend(fs_ext);
    g_cpu.Unit("%");
    debug.Watch(g_cpu);
    debug.Watch(g_in);
    debug.Watch(g_irs);
    host.Extend(debug);
    host.Jacks(kJacks);
    if (daisy::System::GetTickFreq() != 0u)
    {
        ticks_per_block = static_cast<float>(daisy::System::GetTickFreq())
                        * static_cast<float>(hw.BlockSize()) / sr;
        over_limit = static_cast<uint32_t>(0.9f * ticks_per_block);
    }
    crash::Mark(crash::kHostSetup);

    presets.Manage(pager);
    presets.Manage(settings);
    buttons.Global(b_amp).Global(b_cab).Global(b_room);
    presets.Manage(buttons);
    host.Fast(pager, settings);
    presets.UseNames();

    loop.Use(pager)
        .Use(settings)
        .Use(knob_cv)
        .Use(page_main)
        .Use(buttons)
        .Use(host)
        .OnPoll(OnPoll)
        .OnFrame(OnFrame)
        .OnRender(OnRender);

    crash::Mark(crash::kLoopSetup);
    presets.Init();
    presets.BootLoad();
    {
        const Presets::SlotInfo info = presets.InfoFor(kStateSlot);
        if (info.valid && info.schema_match) presets.Load(kStateSlot);
    }

    autosave_ok = presets.FitsInSlot() && presets.LiveSize() <= sizeof(hash_buf);
    state_hash  = saved_hash = autosave_ok ? LiveHash() : 0u;
    crash::Mark(crash::kPresets);

    debug.Info("Rackstack " RACKSTACK_VERSION " (" RACKSTACK_GIT_HASH "), Alchemy SDK " ALCHEMY_SDK_VERSION);
    if (!autosave_ok) debug.Warn("State too large to autosave");

    boot_ms = daisy::System::GetNow();
    loop.Tick();      /* settings and knobs wired before the audio reads them */
    crash::Mark(crash::kFirstFrame);
    hw.StartAudio(AudioCallback);
    crash::Mark(crash::kAudioStarted);

    loop.Tick();
    crash::Mark(crash::kFirstTick);
    for (;;) loop.Tick();
}
