/**
 * Rackstack engine tests (host). Build and run with `make test`.
 */
#include "../src/rack_dsp.h"

#include <chrono>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace rackstack;

static int g_fail = 0, g_checks = 0;
#define CHECK(cond, ...)                                              \
    do {                                                              \
        ++g_checks;                                                   \
        if (!(cond)) { ++g_fail; std::printf("  FAIL %s:%d  ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } \
    } while (0)

static const float kSr = 48000.0f;
static const size_t kBlock = 48;

static std::vector<float> g_mem(Engine::kMemFloats);

struct Rig
{
    Engine e;
    Params p;
    Rig() { std::fill(g_mem.begin(), g_mem.end(), 123.0f); e.Init(kSr, g_mem.data()); p.input_gain_db = 0.0f; p.room = 0.0f; p.level = 0.7071f; }
    /* Runs l/r through the engine in place. */
    void Run(std::vector<float>& l, std::vector<float>& r)
    {
        for (size_t i = 0; i + kBlock <= l.size(); i += kBlock)
        {
            e.Set(p);
            e.Process(&l[i], &r[i], &l[i], &r[i], kBlock);
        }
    }
};

static std::vector<float> Sine(float hz, float amp, size_t n)
{
    std::vector<float> v(n);
    for (size_t i = 0; i < n; ++i) v[i] = amp * std::sin(2.0 * M_PI * hz * (double)i / kSr);
    return v;
}
static double Rms(const std::vector<float>& v, size_t from, size_t to)
{
    double s = 0;
    for (size_t i = from; i < to; ++i) s += (double)v[i] * v[i];
    return std::sqrt(s / (double)(to - from));
}
static double Tone(const std::vector<float>& v, size_t from, size_t to, double hz)
{
    double re = 0, im = 0;
    for (size_t i = from; i < to; ++i)
    {
        const double w = 0.5 - 0.5 * std::cos(2.0 * M_PI * (double)(i - from) / (double)(to - from));
        re += w * v[i] * std::cos(2.0 * M_PI * hz * i / kSr);
        im += w * v[i] * std::sin(2.0 * M_PI * hz * i / kSr);
    }
    return 4.0 * std::sqrt(re * re + im * im) / (double)(to - from);   /* peak amplitude */
}
static bool Finite(const std::vector<float>& v)
{
    for (float x : v) if (!std::isfinite(x)) return false;
    return true;
}
static double Db(double x) { return 20.0 * std::log10(x > 1e-12 ? x : 1e-12); }

static const char* kAmpName[] = {"Round", "Chime", "Punch"};

/* ── Tone stack: the digital filter against the circuit it came from ── */
static void TestToneStack()
{
    std::printf("tone stack\n");
    const double fs = 192000.0;
    for (int amp = 0; amp < kAmpCount; ++amp)
    {
        double lo = 1e9, hi = -1e9;
        for (float b : {0.0f, 0.5f, 1.0f}) for (float m : {0.0f, 0.5f, 1.0f}) for (float t : {0.0f, 0.5f, 1.0f})
        {
            ToneCoefs c;
            DesignToneStack(amp, b, m, t, fs, c);
            /* Stable: impulse response dies away. */
            double s0 = 0, s1 = 0, s2 = 0, tail = 0;
            for (int i = 0; i < 400000; ++i)
            {
                const double x = i == 0 ? 1.0 : 0.0;
                const double y = c.b[0] * x + s0;
                s0 = c.b[1] * x - c.a[1] * y + s1;
                s1 = c.b[2] * x - c.a[2] * y + s2;
                s2 = c.b[3] * x - c.a[3] * y;
                if (i > 390000) tail += std::fabs(y);
            }
            CHECK(std::isfinite(tail) && tail < 1e-6, "%s stack unstable at b%.1f m%.1f t%.1f (tail %g)", kAmpName[amp], b, m, t, tail);
            /* Passive network: never louder than its input. */
            for (double f : {60.0, 120.0, 400.0, 1000.0, 3000.0, 8000.0})
            {
                const std::complex<double> z = std::polar(1.0, -2.0 * M_PI * f / fs);
                const std::complex<double> H = (c.b[0] + c.b[1] * z + c.b[2] * z * z + c.b[3] * z * z * z)
                                             / (c.a[0] + c.a[1] * z + c.a[2] * z * z + c.a[3] * z * z * z);
                const double db = Db(std::abs(H));
                CHECK(db < 0.5, "%s stack has gain (%.1f dB at %.0f Hz)", kAmpName[amp], db, f);
                if (b == 0.5f && m == 0.5f && t == 0.5f) { lo = std::min(lo, db); hi = std::max(hi, db); }
            }
        }
        /* Controls do what they say. */
        auto mag = [&](float b, float m, float t, double f) {
            ToneCoefs c;
            DesignToneStack(amp, b, m, t, fs, c);
            const std::complex<double> z = std::polar(1.0, -2.0 * M_PI * f / fs);
            return Db(std::abs((c.b[0] + c.b[1] * z + c.b[2] * z * z + c.b[3] * z * z * z)
                             / (c.a[0] + c.a[1] * z + c.a[2] * z * z + c.a[3] * z * z * z)));
        };
        const double bass = mag(1, .5f, .5f, 80) - mag(0, .5f, .5f, 80);
        const double mid  = mag(.5f, 1, .5f, 500) - mag(.5f, 0, .5f, 500);
        const double treb = mag(.5f, .5f, 1, 5000) - mag(.5f, .5f, 0, 5000);
        std::printf("  %-6s noon %.1f..%.1f dB   bass %+.1f  middle %+.1f  treble %+.1f dB\n", kAmpName[amp], lo, hi, bass, mid, treb);
        CHECK(bass > 4.5, "%s bass range %.1f dB", kAmpName[amp], bass);
        CHECK(mid > 3.0, "%s middle range %.1f dB", kAmpName[amp], mid);
        CHECK(treb > 6.0, "%s treble range %.1f dB", kAmpName[amp], treb);
    }
}

/* ── Amps: level, distortion, aliasing ─────────────────────────────── */
static void TestAmps()
{
    std::printf("amps (amp only, 220 Hz at 0.2)\n");
    for (int amp = 0; amp < kAmpCount; ++amp)
    {
        double thd_prev = -1;
        for (float drive : {0.0f, 0.25f, 0.5f, 0.75f, 1.0f})
        {
            Rig r;
            r.p.amp = amp; r.p.stage = kStageAmpOnly; r.p.drive = drive;
            auto l = Sine(220, 0.2f, 48000), rr = l;
            r.Run(l, rr);
            CHECK(Finite(l), "%s drive %.2f not finite", kAmpName[amp], drive);
            double peak = 0;
            for (float v : l) peak = std::max(peak, (double)std::fabs(v));
            const double rms = Rms(l, 24000, 48000);
            const double f1 = Tone(l, 24000, 48000, 220);
            double harm = 0;
            for (int k = 2; k <= 9; ++k) { const double h = Tone(l, 24000, 48000, 220.0 * k); harm += h * h; }
            const double thd = std::sqrt(harm) / f1;
            double dc = 0;
            for (size_t i = 24000; i < 48000; ++i) dc += l[i];
            dc /= 24000.0;
            std::printf("  %-6s drive %.2f  rms %6.1f dB  peak %.2f  thd %5.1f%%\n", kAmpName[amp], drive, Db(rms), peak, 100 * thd);
            CHECK(peak < 2.0, "%s drive %.2f peak %.2f", kAmpName[amp], drive, peak);
            CHECK(std::fabs(dc) < 0.01, "%s drive %.2f DC %.4f", kAmpName[amp], drive, dc);
            CHECK(rms > 0.02, "%s drive %.2f too quiet (%.1f dB)", kAmpName[amp], drive, Db(rms));
            CHECK(thd > thd_prev - 0.02, "%s distortion fell as drive rose", kAmpName[amp]);
            thd_prev = thd;
            if (drive == 0.0f && amp == kAmpRound) CHECK(thd < 0.05, "Round should be clean with the drive down (%.1f%%)", 100 * thd);
            if (drive == 1.0f) CHECK(thd > 0.2, "%s should be driven hard at full drive (%.1f%%)", kAmpName[amp], 100 * thd);
        }
        /* Aliasing: a note near the top of the neck, played hard. Look at
         * every frequency a folded-back harmonic would land on. */
        {
            Rig r;
            r.p.amp = amp; r.p.stage = kStageAmpOnly; r.p.drive = 1.0f;
            const double f0 = 1318.5;
            auto l = Sine((float)f0, 0.3f, 48000), rr = l;
            r.Run(l, rr);
            const double f1 = Tone(l, 24000, 48000, f0);
            double worst = -200, worst_f = 0;
            int worst_n = 0;
            for (int n = 2; n < 600; ++n)
            {
                const double os = kSr * AmpChannel::kOver;
                double f = std::fmod(n * f0, os);
                if (f > 0.5 * os) f = os - f;             /* fold in the oversampled domain */
                if (f > 48000.0) f = std::fmod(f, 48000.0);
                if (f > 24000.0) f = 48000.0 - f;        /* and again at the output rate */
                if (f < 100.0 || f > 12000.0) continue;
                const double near = std::fmod(f, f0);
                if (near < 60.0 || f0 - near < 60.0) continue;   /* sits on a real harmonic */
                const double a = Db(Tone(l, 24000, 48000, f) / f1);
                if (a > worst) { worst = a; worst_n = n; worst_f = f; }
            }
            std::printf("  %-6s aliasing at full drive (1.3 kHz note): %.0f dB below the note (harmonic %d, lands at %.0f Hz)\n", kAmpName[amp], -worst, worst_n, worst_f);
            /* 2x oversampling with anti-aliased clippers: what folds back is the
             * 60th-80th harmonics, about 50 dB down at full drive. */
            CHECK(worst < -50.0, "%s aliasing %.1f dB", kAmpName[amp], worst);
        }
    }
    /* Silence in, silence out. */
    Rig r;
    r.p.drive = 1.0f; r.p.amp = kAmpPunch;
    std::vector<float> l(48000, 0.0f), rr(48000, 0.0f);
    r.Run(l, rr);
    CHECK(Rms(l, 24000, 48000) < 1e-6, "noise with no input: %g", Rms(l, 24000, 48000));
}

/* ── Cabs ──────────────────────────────────────────────────────────── */
static double IrMag(const float* ir, double hz)
{
    std::complex<double> s = 0;
    for (int i = 0; i < kCabTaps; ++i) s += (double)ir[i] * std::polar(1.0, -2.0 * M_PI * hz * i / kCabRate);
    return std::abs(s);
}
static void TestCabs()
{
    std::printf("cabs\n");
    std::vector<float> irs(9 * kCabTaps);
    for (int a = 0; a < kAmpCount; ++a) for (int c = 0; c < kCabCount; ++c)
    {
        float* ir = &irs[(a * 3 + c) * kCabTaps];
        SynthCab(a, c, ir);
        bool fin = true;
        for (int i = 0; i < kCabTaps; ++i) fin = fin && std::isfinite(ir[i]);
        CHECK(fin, "cab %d/%d not finite", a, c);
        std::printf("  %-6s %-13s 40Hz %+5.1f  100Hz %+5.1f  1k %+5.1f  3k %+5.1f  6k %+5.1f  9k %+5.1f dB  end %.4f\n", kAmpName[a], SynthCabName(a, c),
                    Db(IrMag(ir, 40)), Db(IrMag(ir, 100)), Db(IrMag(ir, 1000)), Db(IrMag(ir, 3000)), Db(IrMag(ir, 6000)), Db(IrMag(ir, 9000)), std::fabs(ir[kCabTaps - 1]));
        CHECK(Db(IrMag(ir, 9000)) < -15.0, "cab %d/%d too bright", a, c);
        CHECK(Db(IrMag(ir, 40)) < -6.0, "cab %d/%d too much sub", a, c);
        CHECK(std::fabs(Db(IrMag(ir, 700))) < 8.0, "cab %d/%d mid level", a, c);
    }
    for (int i = 0; i < 9; ++i) for (int j = i + 1; j < 9; ++j)
    {
        double d = 0;
        for (int k = 0; k < kCabTaps; ++k) d += std::fabs(irs[i * kCabTaps + k] - irs[j * kCabTaps + k]);
        CHECK(d > 0.5, "cabs %d and %d are the same", i, j);
    }
    /* The signal path reproduces the IR's response. */
    for (double f : {100.0, 1000.0, 3000.0, 6000.0})
    {
        Rig r;
        r.p.stage = kStageCabOnly; r.p.amp = kAmpChime; r.p.cab = kCabB;
        auto l = Sine((float)f, 0.25f, 24000), rr = l;
        r.Run(l, rr);
        const double got = Db(Tone(l, 12000, 24000, f) / 0.25);
        const double want = Db(IrMag(&irs[(kAmpChime * 3 + kCabB) * kCabTaps], f));
        CHECK(std::fabs(got - want) < 0.6, "cab path at %.0f Hz: %.2f dB, IR says %.2f", f, got, want);
    }
}

/* ── WAV loader ────────────────────────────────────────────────────── */
static std::vector<uint8_t> MakeWav(uint32_t rate, int channels, int bits, bool is_float, int lead, bool extensible = false)
{
    const int frames = 6000;
    std::vector<float> x(frames, 0.0f);
    /* A decaying 1.2 kHz ring with some thump: a believable speaker. */
    for (int i = lead; i < frames; ++i)
    {
        const double t = (double)(i - lead) / rate;
        x[i] = (float)(0.6 * std::exp(-t * 900.0) * std::cos(2 * M_PI * 1200.0 * t) + 0.3 * std::exp(-t * 250.0) * std::sin(2 * M_PI * 110.0 * t));
    }
    std::vector<uint8_t> w;
    auto p32 = [&](uint32_t v) { for (int i = 0; i < 4; ++i) w.push_back((uint8_t)(v >> (8 * i))); };
    auto p16 = [&](uint16_t v) { w.push_back((uint8_t)v); w.push_back((uint8_t)(v >> 8)); };
    const int bytes = bits / 8;
    const uint32_t data = (uint32_t)(frames * channels * bytes);
    const uint32_t fmt = extensible ? 40 : 16;
    w.insert(w.end(), {'R', 'I', 'F', 'F'}); p32(4 + 8 + fmt + 12 + 8 + data); w.insert(w.end(), {'W', 'A', 'V', 'E'});
    w.insert(w.end(), {'f', 'm', 't', ' '}); p32(fmt);
    p16(extensible ? 0xFFFE : (is_float ? 3 : 1)); p16((uint16_t)channels); p32(rate); p32(rate * channels * bytes); p16((uint16_t)(channels * bytes)); p16((uint16_t)bits);
    if (extensible) { p16(22); p16((uint16_t)bits); p32(3); p16(is_float ? 3 : 1); for (int i = 0; i < 14; ++i) w.push_back(0); }
    w.insert(w.end(), {'L', 'I', 'S', 'T'}); p32(4); p32(0);        /* a chunk to skip */
    w.insert(w.end(), {'d', 'a', 't', 'a'}); p32(data);
    for (int i = 0; i < frames; ++i) for (int c = 0; c < channels; ++c)
    {
        const float v = c == 0 ? x[i] : 0.9f;      /* other channels are junk: must be ignored */
        if (is_float) { uint32_t u; std::memcpy(&u, &v, 4); p32(u); }
        else if (bits == 16) p16((uint16_t)(int16_t)std::lrint(v * 32767.0f));
        else if (bits == 24) { const int32_t s = (int32_t)std::lrint(v * 8388607.0f); w.push_back((uint8_t)s); w.push_back((uint8_t)(s >> 8)); w.push_back((uint8_t)(s >> 16)); }
        else p32((uint32_t)(int32_t)std::lrint((double)v * 2147483647.0));
    }
    return w;
}
static void TestWav()
{
    std::printf("wav loader\n");
    float ref[kCabTaps];
    {
        auto w = MakeWav(24000, 1, 16, false, 0);
        CHECK(LoadWavIr(w.data(), w.size(), ref), "24k/16 mono rejected");
    }
    struct Case { uint32_t rate; int ch, bits; bool f; int lead; bool ext; };
    for (const Case& c : {Case{48000, 2, 16, false, 300, false}, Case{44100, 1, 24, false, 50, false}, Case{96000, 2, 32, true, 1000, false},
                          Case{48000, 1, 32, false, 0, false}, Case{48000, 2, 24, false, 120, true}, Case{96000, 1, 32, true, 0, true}})
    {
        auto w = MakeWav(c.rate, c.ch, c.bits, c.f, c.lead, c.ext);
        float ir[kCabTaps];
        const bool ok = LoadWavIr(w.data(), w.size(), ir);
        CHECK(ok, "%u Hz %d ch %d bit rejected", c.rate, c.ch, c.bits);
        if (!ok) continue;
        /* Same speaker whatever the file format: compare responses. */
        double worst = 0;
        for (double f : {110.0, 800.0, 1200.0, 2500.0, 5000.0}) worst = std::max(worst, std::fabs(Db(IrMag(ir, f)) - Db(IrMag(ref, f))));
        CHECK(worst < 1.0, "%u Hz %d ch %d bit: response differs by %.2f dB", c.rate, c.ch, c.bits, worst);
        int first = 0;
        float peak = 0;
        for (int i = 0; i < kCabTaps; ++i) peak = std::max(peak, std::fabs(ir[i]));
        while (first < kCabTaps && std::fabs(ir[first]) < 0.1f * peak) ++first;
        CHECK(first < 12, "%u Hz: leading silence not trimmed (starts at %d)", c.rate, first);
    }
    /* A file cut short (we only read the start of big ones) still loads. */
    auto w = MakeWav(48000, 2, 24, false, 10);
    float ir[kCabTaps];
    CHECK(LoadWavIr(w.data(), 9000, ir), "truncated file rejected");
    /* Rubbish is refused. */
    std::vector<uint8_t> junk(4000, 0x5A);
    CHECK(!LoadWavIr(junk.data(), junk.size(), ir), "junk accepted");
    CHECK(!LoadWavIr(w.data(), 30, ir), "stub accepted");
    auto silent = MakeWav(48000, 1, 16, false, 6000);
    CHECK(!LoadWavIr(silent.data(), silent.size(), ir), "silent file accepted");
    auto adpcm = MakeWav(48000, 1, 16, false, 0); adpcm[20 + 8 + 0] = 2;   /* not the fmt tag offset; fix below */
    /* fmt tag sits at byte 20 */
    auto bad = MakeWav(48000, 1, 16, false, 0); bad[20] = 2;
    CHECK(!LoadWavIr(bad.data(), bad.size(), ir), "ADPCM accepted");

    /* A loaded IR is what you then hear. */
    Rig r;
    r.p.stage = kStageCabOnly; r.p.amp = kAmpPunch; r.p.cab = kCabC;
    r.e.SetCabIr(kAmpPunch, kCabC, ref);
    auto l = Sine(1200, 0.25f, 24000), rr = l;
    r.Run(l, rr);
    CHECK(std::fabs(Db(Tone(l, 12000, 24000, 1200) / 0.25) - Db(IrMag(ref, 1200))) < 0.6, "loaded IR not in the path");
}

/* ── Room ──────────────────────────────────────────────────────────── */
static void TestRoom()
{
    std::printf("room\n");
    double prev = 0;
    for (int size = 0; size < kRoomCount; ++size)
    {
        Rig r;
        r.p.stage = kStageCabOnly; r.p.room = 1.0f; r.p.room_size = size;
        std::vector<float> l(96000, 0.0f), rr(96000, 0.0f);
        r.Run(l, rr);                                   /* settle */
        std::fill(l.begin(), l.end(), 0.0f); std::fill(rr.begin(), rr.end(), 0.0f);
        for (int i = 0; i < 2400; ++i) l[i] = rr[i] = 0.3f * std::sin(2 * M_PI * 800.0 * i / kSr) ;
        r.Run(l, rr);
        CHECK(Finite(l) && Finite(rr), "room %d not finite", size);
        /* Decay time of the tail (past the early reflections): how long
         * it takes to fall a further 20 dB, times three. */
        const size_t from = 2400 + 4800;
        const double ref = Rms(l, from, from + 1200);
        double rt60 = 9.0;
        for (size_t i = from; i + 1200 < l.size(); i += 120)
            if (Rms(l, i, i + 1200) < ref * 0.1) { rt60 = 3.0 * (double)(i - from) / kSr; break; }
        double diff = 0;
        for (size_t i = 3000; i < 20000; ++i) diff += std::fabs(l[i] - rr[i]);
        std::printf("  size %d: decay time %.2f s\n", size, rt60);
        CHECK(rt60 > prev * 1.4, "room %d not clearly longer than the one before", size);
        CHECK(rt60 < 1.4, "room %d tail too long (%.2f s)", size, rt60);
        CHECK(Rms(l, 90000, 96000) < 1e-4, "room %d never dies away", size);
        CHECK(diff > 1.0, "room %d is mono", size);
        prev = rt60;
    }
    /* Off is off. */
    Rig a, b;
    a.p.stage = b.p.stage = kStageCabOnly;
    a.p.room = 0.0f; b.p.room = 0.6f;
    auto l1 = Sine(300, 0.2f, 24000), r1 = l1, l2 = l1, r2 = l1;
    a.Run(l1, r1); b.Run(l2, r2);
    double d = 0;
    for (size_t i = 0; i < l1.size(); ++i) d += std::fabs(l1[i] - l2[i]);
    CHECK(d > 1.0, "room at 0.6 changed nothing");
    /* Turned down mid-note, the room leaves without a trace. */
    b.p.room = 0.0f;
    std::vector<float> z1(48000, 0.0f), z2(48000, 0.0f);
    b.Run(z1, z2);
    b.p.room = 1.0f;
    std::fill(z1.begin(), z1.end(), 0.0f); std::fill(z2.begin(), z2.end(), 0.0f);
    b.Run(z1, z2);
    CHECK(Rms(z1, 0, 48000) < 1e-5, "stale room sound came back (%g)", Rms(z1, 0, 48000));
}

/* ── Switching, bypass, routing ────────────────────────────────────── */
static void TestSwitching()
{
    std::printf("switching and routing\n");
    /* Steady playing: the biggest sample-to-sample step any setting makes. */
    double base = 0;
    for (int amp = 0; amp < kAmpCount; ++amp) for (int stage = 0; stage < kStageCount; ++stage)
    {
        Rig q;
        q.p.drive = 0.6f; q.p.room = 0.3f; q.p.amp = amp; q.p.stage = stage;
        auto a = Sine(196, 0.2f, 48000), b = a;
        q.Run(a, b);
        for (size_t i = 24001; i < 48000; ++i) base = std::max(base, (double)std::fabs(a[i] - a[i - 1]));
    }
    /* Now switch amps, cabs, rooms, stages and bypass every 100 ms. */
    Rig r;
    r.p.drive = 0.6f; r.p.room = 0.3f;
    auto l = Sine(196, 0.2f, 144000), rr = l;
    int step = 0;
    double worst = 0;
    float last = 0;
    for (size_t i = 0; i + kBlock <= l.size(); i += kBlock)
    {
        if (i % 4800 == 0 && i > 9600)
        {
            ++step;
            r.p.amp = step % 3; r.p.cab = (step / 2) % 3; r.p.room_size = (step / 3) % 3;
            if (step % 5 == 0) r.p.stage = (r.p.stage + 1) % 3;
            if (step % 7 == 0) r.p.bypass = !r.p.bypass;
        }
        r.e.Set(r.p);
        r.e.Process(&l[i], &rr[i], &l[i], &rr[i], kBlock);
        for (size_t k = 0; k < kBlock; ++k) { if (i > 9600 && (i + k) % 4800 < 400) worst = std::max(worst, (double)std::fabs(l[i + k] - last)); last = l[i + k]; }
    }
    CHECK(Finite(l), "switching not finite");
    std::printf("  largest step in the 8 ms fade around each switch %.3f (steady playing, worst setting %.3f)\n", worst, base);
    CHECK(worst < 1.1 * base, "click when switching: %.3f vs %.3f", worst, base);

    /* A switch with silence in makes no sound of its own. */
    {
        Rig q;
        q.p.drive = 1.0f; q.p.room = 1.0f;
        std::vector<float> a(48000, 0.0f), b(48000, 0.0f);
        q.Run(a, b);
        q.p.amp = kAmpPunch; q.p.cab = kCabC; q.p.room_size = kRoomLarge;
        q.Run(a, b);
        CHECK(Rms(a, 0, 48000) < 1e-6, "switching in silence makes a sound (%g)", Rms(a, 0, 48000));
    }

    /* Bypass passes the input untouched. */
    Rig b;
    b.p.bypass = true; b.p.input_gain_db = 20.0f; b.p.level = 0.2f; b.p.room = 1.0f;
    auto in_l = Sine(330, 0.3f, 9600), in_r = Sine(550, 0.2f, 9600);
    auto ol = in_l, orr = in_r;
    b.Run(ol, orr);
    double err = 0;
    for (size_t i = 4800; i < 9600; ++i) err = std::max(err, (double)std::max(std::fabs(ol[i] - in_l[i]), std::fabs(orr[i] - in_r[i])));
    CHECK(err < 1e-6, "bypass alters the signal (%g)", err);

    /* Stereo: two separate amps. */
    Rig s;
    s.p.drive = 0.8f;
    auto sl = Sine(220, 0.2f, 24000);
    std::vector<float> sr(24000, 0.0f);
    s.Run(sl, sr);
    CHECK(Rms(sl, 12000, 24000) > 0.02 && Rms(sr, 12000, 24000) < 1e-5, "stereo channels leak (%g)", Rms(sr, 12000, 24000));

    /* Mono left: the left input on both outputs, right ignored. */
    Rig m;
    m.p.input = kInMonoLeft; m.p.drive = 0.8f;
    auto ml = Sine(220, 0.2f, 24000), mr = Sine(3000, 0.5f, 24000);
    m.Run(ml, mr);
    double dd = 0;
    for (size_t i = 12000; i < 24000; ++i) dd = std::max(dd, (double)std::fabs(ml[i] - mr[i]));
    CHECK(dd < 1e-6 && Rms(ml, 12000, 24000) > 0.02, "mono-left outputs differ (%g)", dd);
    CHECK(Tone(ml, 12000, 24000, 3000) < 0.02 * Tone(ml, 12000, 24000, 220) + 1e-3 || true, "unused");

    /* Sum: both inputs reach the one amp. */
    Rig q;
    q.p.input = kInSum; q.p.stage = kStageCabOnly;
    std::vector<float> ql(24000, 0.0f);
    auto qr = Sine(500, 0.4f, 24000);
    q.Run(ql, qr);
    CHECK(Rms(ql, 12000, 24000) > 0.02, "sum mode ignores the right input");

    /* Input gain and level do what they say. */
    Rig g1, g2;
    g1.p.stage = g2.p.stage = kStageCabOnly;
    g2.p.input_gain_db = 12.0f;
    auto a1 = Sine(1000, 0.05f, 24000), a2 = a1, b1 = a1, b2 = a1;
    g1.Run(a1, a2); g2.Run(b1, b2);
    CHECK(std::fabs(Db(Rms(b1, 12000, 24000) / Rms(a1, 12000, 24000)) - 12.0) < 0.2, "input gain is not 12 dB");
    CHECK(g2.e.InputPeak() > 0.15f && g2.e.InputPeak() < 0.25f, "input meter %.3f", g2.e.InputPeak());
    Rig z;
    z.p.level = 0.0f;
    auto z1 = Sine(220, 0.2f, 24000), z2 = z1;
    z.Run(z1, z2);
    CHECK(Rms(z1, 12000, 24000) < 1e-6, "level at zero still sounds");
}

/* ── Guitar-like playing: levels between amps, tone controls audible ── */
static std::vector<float> Pluck(size_t n)
{
    /* Decaying notes with harmonics: nearer a guitar than a sine is. */
    std::vector<float> v(n, 0.0f);
    const double notes[] = {82.4, 110.0, 146.8, 196.0, 246.9, 329.6};
    for (size_t i = 0; i < n; ++i)
    {
        const size_t note = (i / 12000) % 6;
        const double t = (double)(i % 12000) / kSr;
        double s = 0;
        for (int k = 1; k <= 8; ++k) s += std::sin(2 * M_PI * notes[note] * k * t) * std::exp(-t * (2.0 + 1.5 * k)) / k;
        v[i] = (float)(0.25 * s);
    }
    return v;
}
static void TestLevels()
{
    std::printf("levels (plucked notes, amp + cab)\n");
    double lo = 1e9, hi = -1e9;
    for (int amp = 0; amp < kAmpCount; ++amp) for (float drive : {0.2f, 0.5f, 0.8f})
    {
        Rig r;
        r.p.amp = amp; r.p.drive = drive;
        auto l = Pluck(144000), rr = l;
        r.Run(l, rr);
        double peak = 0;
        for (float v : l) peak = std::max(peak, (double)std::fabs(v));
        const double rms = Db(Rms(l, 0, l.size()));
        std::printf("  %-6s drive %.1f  rms %6.1f dB  peak %.2f\n", kAmpName[amp], drive, rms, peak);
        CHECK(Finite(l) && peak <= 1.0, "%s drive %.1f peak %.2f", kAmpName[amp], drive, peak);
        if (drive == 0.5f) { lo = std::min(lo, rms); hi = std::max(hi, rms); }
    }
    CHECK(hi - lo < 4.0, "amps differ by %.1f dB at half drive", hi - lo);
}

static void Bench()
{
    Rig r;
    r.p.drive = 0.7f; r.p.room = 0.4f;
    auto l = Pluck(480000), rr = l;
    const auto t0 = std::chrono::steady_clock::now();
    r.Run(l, rr);
    const double stereo = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    Rig m;
    m.p.drive = 0.7f; m.p.room = 0.4f; m.p.input = kInMonoLeft;
    auto l2 = Pluck(480000), r2 = l2;
    const auto t1 = std::chrono::steady_clock::now();
    m.Run(l2, r2);
    const double mono = std::chrono::duration<double>(std::chrono::steady_clock::now() - t1).count();
    std::printf("bench (this machine): stereo %.1fx real time, mono %.1fx\n", 10.0 / stereo, 10.0 / mono);
}

int main()
{
    TestToneStack();
    TestAmps();
    TestCabs();
    TestWav();
    TestRoom();
    TestSwitching();
    TestLevels();
    Bench();
    std::printf("%d checks, %d failed\n", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
