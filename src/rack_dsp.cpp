/**
 * @file rack_dsp.cpp
 * @brief Rackstack audio engine. See rack_dsp.h.
 */
#include "rack_dsp.h"

#include <cmath>
#include <cstring>

namespace rackstack {

namespace {

constexpr float kPi = 3.14159265358979f;

inline float Clamp(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

/** tanh, near enough (Pade), exact +-1 beyond +-3 with a smooth join. */
inline float FastTanh(float x)
{
    x = Clamp(x, -3.0f, 3.0f);
    const float x2 = x * x;
    return x * (27.0f + x2) / (27.0f + 9.0f * x2);
}

/** Natural log of a normal positive float without a library call: the
 *  exponent from the float's bits, the mantissa (folded into
 *  [0.707, 1.414)) by the atanh series. Error below 1e-7 over the range the
 *  clippers use. */
inline float FastLn(float u)
{
    uint32_t bits;
    std::memcpy(&bits, &u, 4);
    int e = (int)((bits >> 23) & 0xFFu) - 127;
    bits = (bits & 0x007FFFFFu) | 0x3F800000u;           /* mantissa in [1, 2) */
    float m;
    std::memcpy(&m, &bits, 4);
    if (m > 1.41421356f) { m *= 0.5f; ++e; }
    const float t = (m - 1.0f) / (m + 1.0f), t2 = t * t;
    return (float)e * 0.693147181f
         + 2.0f * t * (1.0f + t2 * (0.333333333f + t2 * (0.2f + t2 * (0.142857143f + t2 * 0.111111111f))));
}

/** Antiderivative of FastTanh (continuous across the +-3 join). */
inline float TanhInt(float x)
{
    const float a = x < 0.0f ? -x : x;
    if (a >= 3.0f) return a - 3.0f + 6.74294f;
    return a * a * (1.0f / 18.0f) + 1.33333333f * FastLn(9.0f * a * a + 27.0f);
}

/** FastTanh with first-order antiderivative anti-aliasing: the clipper's
 *  output is averaged over each sample step, which removes most of the
 *  harmonics that would otherwise fold back. @p x1 / @p f1 carry the
 *  previous input and its antiderivative. */
inline float ClipAdaa(float x, float& x1, float& f1)
{
    const float fx = TanhInt(x);
    const float d = x - x1;
    float y;
    if (d > 2e-3f || d < -2e-3f) y = (fx - f1) / d;
    else                         y = FastTanh(0.5f * (x + x1));
    x1 = x;
    f1 = fx;
    return y;
}

/** Unity below 0.7, then bends smoothly to never pass 1.0. */
inline float SoftLimit(float x)
{
    const float a = x < 0.0f ? -x : x;
    if (a <= 0.7f) return x;
    const float y = 0.7f + 0.3f * FastTanh((a - 0.7f) * (1.0f / 0.3f));
    return x < 0.0f ? -y : y;
}

inline float Dot(const float* a, const float* b, int n)
{
    float s0 = 0, s1 = 0, s2 = 0, s3 = 0;
    for (int i = 0; i < n; i += 4)
    {
        s0 += a[i] * b[i];
        s1 += a[i + 1] * b[i + 1];
        s2 += a[i + 2] * b[i + 2];
        s3 += a[i + 3] * b[i + 3];
    }
    return (s0 + s1) + (s2 + s3);
}

/** Half-band decimation: @p x newest first at the higher rate; the odd
 *  samples against the @p n odd taps @p hb, plus the centre tap. */
inline float HalfbandDown(const float* x, const float* hb, int n)
{
    float s0 = 0, s1 = 0;
    for (int i = 0; i < n; i += 2)
    {
        s0 += x[2 * i + 1] * hb[i];
        s1 += x[2 * i + 3] * hb[i + 1];
    }
    return (s0 + s1) + 0.5f * x[n];
}

double BesselI0(double x)
{
    double sum = 1.0, term = 1.0;
    for (int k = 1; k < 40; ++k)
    {
        term *= (x / (2.0 * k)) * (x / (2.0 * k));
        sum += term;
        if (term < 1e-12 * sum) break;
    }
    return sum;
}

inline float OnePole(float hz, float fs) { return 1.0f - std::exp(-2.0f * kPi * hz / fs); }

/* ── RBJ biquads, used offline to draw the built-in cabs ───────────── */
struct Biquad
{
    double b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0;
    double Run(double x)
    {
        const double y = b0 * x + z1;
        z1 = b1 * x - a1 * y + z2;
        z2 = b2 * x - a2 * y;
        return y;
    }
    void Set(double B0, double B1, double B2, double A0, double A1, double A2)
    {
        b0 = B0 / A0; b1 = B1 / A0; b2 = B2 / A0; a1 = A1 / A0; a2 = A2 / A0;
    }
    void Highpass(double f, double q, double fs)
    {
        const double w = 2 * M_PI * f / fs, c = std::cos(w), al = std::sin(w) / (2 * q);
        Set((1 + c) / 2, -(1 + c), (1 + c) / 2, 1 + al, -2 * c, 1 - al);
    }
    void Lowpass(double f, double q, double fs)
    {
        const double w = 2 * M_PI * f / fs, c = std::cos(w), al = std::sin(w) / (2 * q);
        Set((1 - c) / 2, 1 - c, (1 - c) / 2, 1 + al, -2 * c, 1 - al);
    }
    void Peak(double f, double db, double q, double fs)
    {
        const double A = std::pow(10.0, db / 40.0);
        const double w = 2 * M_PI * f / fs, c = std::cos(w), al = std::sin(w) / (2 * q);
        Set(1 + al * A, -2 * c, 1 - al * A, 1 + al / A, -2 * c, 1 - al / A);
    }
};

/** Fade the tail and set the average level over 200 Hz - 2 kHz to unity,
 *  so every cab (built-in or loaded) sits at the same loudness. */
void FinishIr(float* taps)
{
    constexpr int kFade = 64;
    for (int i = 0; i < kFade; ++i)
    {
        const float w = 0.5f * (1.0f + std::cos(kPi * (float)(i + 1) / (float)(kFade + 1)));
        taps[kCabTaps - kFade + i] *= w;
    }
    double power = 0.0;
    constexpr int kPoints = 16;
    for (int k = 0; k < kPoints; ++k)
    {
        const double f = 200.0 * std::pow(10.0, (double)k / (kPoints - 1));
        const double w = 2.0 * M_PI * f / kCabRate;
        double re = 0, im = 0;
        for (int i = 0; i < kCabTaps; ++i)
        {
            re += taps[i] * std::cos(w * i);
            im -= taps[i] * std::sin(w * i);
        }
        power += re * re + im * im;
    }
    power /= kPoints;
    const float g = power > 1e-20 ? (float)(1.0 / std::sqrt(power)) : 0.0f;
    for (int i = 0; i < kCabTaps; ++i) taps[i] *= g;
}

struct CabShape
{
    const char* name;
    float res_hz, res_q;        /* low resonance (high-pass corner and its bump) */
    float body_hz, body_db;     /* low-mid body                                  */
    float dip_hz, dip_db;       /* mid scoop                                     */
    float pres_hz, pres_db, pres_q;   /* cone break-up peak                      */
    float top_hz, top_q;        /* roll-off (fourth order)                       */
    float notch_hz, notch_db;   /* comb-like notch above the peak                */
};

const CabShape kCabs[kAmpCount][kCabCount] = {
    { /* Round */
        {"1x12 open",   95.0f, 1.3f, 180.0f,  2.0f, 420.0f, -3.0f, 2600.0f, 5.0f, 1.6f, 4800.0f, 0.9f, 3900.0f, -5.0f},
        {"2x10 open",  110.0f, 1.1f, 240.0f,  1.5f, 520.0f, -2.0f, 3100.0f, 6.0f, 1.8f, 5400.0f, 0.8f, 4600.0f, -4.0f},
        {"2x12 open",   82.0f, 1.5f, 150.0f,  3.0f, 380.0f, -4.0f, 2300.0f, 4.0f, 1.4f, 5000.0f, 0.9f, 3600.0f, -6.0f},
    },
    { /* Chime */
        {"2x12 alnico", 100.0f, 1.2f, 200.0f, 1.5f, 600.0f, -2.5f, 2800.0f, 7.0f, 1.7f, 5600.0f, 1.0f, 4300.0f, -5.0f},
        {"1x12 alnico", 115.0f, 1.0f, 260.0f, 1.0f, 700.0f, -2.0f, 3000.0f, 6.0f, 2.0f, 5200.0f, 0.9f, 4100.0f, -4.0f},
        {"4x12 closed",  98.0f, 1.8f, 140.0f, 3.5f, 450.0f, -3.5f, 2500.0f, 5.0f, 1.5f, 4600.0f, 1.0f, 3500.0f, -6.0f},
    },
    { /* Punch */
        {"4x12 vintage", 105.0f, 1.9f, 130.0f, 3.5f, 400.0f, -4.0f, 2400.0f, 6.0f, 1.6f, 4500.0f, 1.1f, 3400.0f, -7.0f},
        {"4x12 modern",   90.0f, 2.1f, 120.0f, 4.0f, 500.0f, -5.5f, 3200.0f, 6.5f, 1.5f, 5200.0f, 1.0f, 4200.0f, -5.0f},
        {"2x12 open",     92.0f, 1.3f, 190.0f, 2.0f, 440.0f, -3.0f, 2700.0f, 5.0f, 1.7f, 5000.0f, 0.9f, 3800.0f, -5.0f},
    },
};

/* Tone stack parts: treble pot, bass pot, middle pot, slope resistor,
 * treble cap, bass cap, middle cap. */
struct StackParts { double R1, R2, R3, R4, C1, C2, C3; };
const StackParts kStacks[kAmpCount] = {
    {250e3, 250e3, 10e3, 100e3, 250e-12, 100e-9, 47e-9},   /* Round: blackface      */
    {1e6,   1e6,   10e3, 100e3,  50e-12,  22e-9, 22e-9},   /* Chime: top boost      */
    {220e3, 1e6,   25e3,  33e3, 470e-12,  22e-9, 22e-9},   /* Punch: British stack  */
};

/** How each amp is put together around its tone stack. */
struct Voicing
{
    bool  stack_first;        /* tone stack before the gain stages (else after) */
    float pre;                /* gain into the first stage                      */
    float bias1, bias2, bias3;
    float stack_makeup;
    float bright_hz, bright_db;   /* bright cap: strongest with the drive low   */
    float drive_lo, drive_hi;     /* gain at the drive control's ends           */
    float pre_hp, couple_hp;
    float g23;
    float post_lp;
    float pa_gain, sag;
    float out_hp, pres_hz, pres_db;
    float trim;
};
const Voicing kVoice[kAmpCount] = {
    /* Round: clean headroom, scooped stack early, late soft break-up. */
    {true,  1.6f, 0.10f, 0.18f, -0.12f, 7.0f, 2800.0f, 7.0f, 0.35f,  45.0f,  70.0f, 25.0f, 1.6f, 6500.0f, 1.3f, 0.35f, 55.0f, 3200.0f, 0.0f, 0.43f},
    /* Chime: bright, no stack loss up front, power stage gives early. */
    {false, 2.4f, 0.14f, 0.22f, -0.10f, 5.5f, 2200.0f, 9.0f, 0.60f, 110.0f, 130.0f, 35.0f, 2.0f, 7500.0f, 1.9f, 0.50f, 65.0f, 3500.0f, 2.0f, 0.32f},
    /* Punch: tight lows in, lots of gain, mid-forward stack after. */
    {false, 2.6f, 0.12f, 0.25f, -0.18f, 5.0f, 1800.0f, 6.0f, 0.70f, 260.0f, 220.0f, 45.0f, 2.6f, 6200.0f, 1.5f, 0.40f, 70.0f, 3000.0f, 4.0f, 0.25f},
};

} // namespace

/* ── Cabs ──────────────────────────────────────────────────────────── */

const char* SynthCabName(int amp, int cab)
{
    amp = amp < 0 ? 0 : (amp >= kAmpCount ? kAmpCount - 1 : amp);
    cab = cab < 0 ? 0 : (cab >= kCabCount ? kCabCount - 1 : cab);
    return kCabs[amp][cab].name;
}

void SynthCab(int amp, int cab, float* taps)
{
    amp = amp < 0 ? 0 : (amp >= kAmpCount ? kAmpCount - 1 : amp);
    cab = cab < 0 ? 0 : (cab >= kCabCount ? kCabCount - 1 : cab);
    const CabShape& c = kCabs[amp][cab];
    const double fs = kCabRate;

    Biquad f[7];
    f[0].Highpass(c.res_hz, c.res_q, fs);
    f[1].Peak(c.body_hz, c.body_db, 0.9, fs);
    f[2].Peak(c.dip_hz, c.dip_db, 1.0, fs);
    f[3].Peak(c.pres_hz, c.pres_db, c.pres_q, fs);
    f[4].Peak(c.notch_hz, c.notch_db, 4.0, fs);
    f[5].Lowpass(c.top_hz, c.top_q, fs);
    f[6].Lowpass(c.top_hz * 1.25, 0.7, fs);

    for (int i = 0; i < kCabTaps; ++i)
    {
        double v = (i == 0) ? 1.0 : 0.0;
        for (Biquad& b : f) v = b.Run(v);
        taps[i] = (float)v;
    }
    FinishIr(taps);
}

namespace {
inline uint32_t Rd32(const uint8_t* p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }
inline uint16_t Rd16(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }
} // namespace

bool LoadWavIr(const uint8_t* data, size_t len, float* taps)
{
    if (data == nullptr || taps == nullptr || len < 44) return false;
    if (std::memcmp(data, "RIFF", 4) != 0 || std::memcmp(data + 8, "WAVE", 4) != 0) return false;

    uint16_t format = 0, channels = 0, bits = 0;
    uint32_t rate = 0;
    const uint8_t* pcm = nullptr;
    size_t pcm_len = 0;

    size_t pos = 12;
    while (pos + 8 <= len)
    {
        const uint8_t* ck = data + pos;
        const size_t size = Rd32(ck + 4);
        const size_t body = pos + 8;
        if (std::memcmp(ck, "fmt ", 4) == 0 && size >= 16 && body + 16 <= len)
        {
            format   = Rd16(data + body);
            channels = Rd16(data + body + 2);
            rate     = Rd32(data + body + 4);
            bits     = Rd16(data + body + 14);
            if (format == 0xFFFE && size >= 26 && body + 26 <= len) format = Rd16(data + body + 24);
        }
        else if (std::memcmp(ck, "data", 4) == 0)
        {
            pcm = data + body;
            pcm_len = (body + size <= len) ? size : len - body;   /* a partial read is fine */
            break;
        }
        pos = body + size + (size & 1u);
    }
    if (pcm == nullptr || channels == 0 || channels > 8 || rate < 8000 || rate > 192000) return false;
    const bool is_float = (format == 3 && bits == 32);
    const bool is_pcm   = (format == 1 && (bits == 16 || bits == 24 || bits == 32));
    if (!is_float && !is_pcm) return false;

    const size_t bytes = bits / 8u;
    const size_t frame = bytes * channels;
    const size_t frames = pcm_len / frame;
    if (frames < 16) return false;

    auto sample = [&](size_t i) -> float {
        const uint8_t* p = pcm + i * frame;
        if (is_float) { float v; std::memcpy(&v, p, 4); return v; }
        if (bits == 16) return (float)(int16_t)Rd16(p) / 32768.0f;
        if (bits == 24) { int32_t v = (int32_t)((uint32_t)p[0] << 8 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 24); return (float)(v >> 8) / 8388608.0f; }
        return (float)(int32_t)Rd32(p) / 2147483648.0f;
    };

    /* Start just before the first sample that matters. */
    float peak = 0.0f;
    for (size_t i = 0; i < frames; ++i)
    {
        const float a = std::fabs(sample(i));
        if (!(a < 1e6f)) return false;          /* NaN or nonsense */
        if (a > peak) peak = a;
    }
    if (peak < 1e-6f) return false;
    size_t start = 0;
    while (start < frames && std::fabs(sample(start)) < 0.02f * peak) ++start;
    /* Keep a little before the onset so the resampling filter's ringing
     * ahead of a sharp attack is not cut off. */

    /* Windowed-sinc resample to the cab rate. */
    constexpr int kPreRoll = 4;
    const double step = (double)rate / (double)kCabRate;        /* source samples per tap */
    const double fc   = step > 1.0 ? 0.46 / step : 0.5;         /* cutoff, cycles/source sample */
    const int    half = (int)std::ceil(12.0 * (step > 1.0 ? step : 1.0));
    for (int i = 0; i < kCabTaps; ++i)
    {
        const double t = (double)start + (double)(i - kPreRoll) * step;
        const long   c = (long)std::floor(t);
        double acc = 0.0;
        for (long k = c - half + 1; k <= c + half; ++k)
        {
            if (k < 0 || (size_t)k >= frames) continue;
            const double d = t - (double)k;
            const double s = std::fabs(d) < 1e-9 ? 2.0 * fc : std::sin(2.0 * M_PI * fc * d) / (M_PI * d);
            const double w = 0.5 * (1.0 + std::cos(M_PI * d / (double)half));
            acc += (double)sample((size_t)k) * s * w;
        }
        taps[i] = (float)acc;
    }
    FinishIr(taps);
    for (int i = 0; i < kCabTaps; ++i)
        if (!std::isfinite(taps[i])) return false;
    return true;
}

/* ── Tone stack ────────────────────────────────────────────────────── */

void DesignToneStack(int amp, float bass, float middle, float treble, double fs, ToneCoefs& out)
{
    amp = amp < 0 ? 0 : (amp >= kAmpCount ? kAmpCount - 1 : amp);
    const StackParts& k = kStacks[amp];
    const double R1 = k.R1, R2 = k.R2, R3 = k.R3, R4 = k.R4, C1 = k.C1, C2 = k.C2, C3 = k.C3;

    const double t = Clamp(treble, 0.0f, 1.0f);
    const double m = Clamp(middle, 0.0f, 1.0f);
    /* Bass pots are log taper: the knob's travel is spread evenly by ear. */
    const double l = std::exp((Clamp(bass, 0.0f, 1.0f) - 1.0) * 3.4);

    const double b1 = t * C1 * R1 + m * C3 * R3 + l * (C1 * R2 + C2 * R2) + (C1 * R3 + C2 * R3);
    const double b2 = t * (C1 * C2 * R1 * R4 + C1 * C3 * R1 * R4)
                    - m * m * (C1 * C3 * R3 * R3 + C2 * C3 * R3 * R3)
                    + m * (C1 * C3 * R1 * R3 + C1 * C3 * R3 * R3 + C2 * C3 * R3 * R3)
                    + l * (C1 * C2 * R1 * R2 + C1 * C2 * R2 * R4 + C1 * C3 * R2 * R4)
                    + l * m * (C1 * C3 * R2 * R3 + C2 * C3 * R2 * R3)
                    + (C1 * C2 * R1 * R3 + C1 * C2 * R3 * R4 + C1 * C3 * R3 * R4);
    const double ccc = C1 * C2 * C3;
    const double b3 = l * m * (ccc * R1 * R2 * R3 + ccc * R2 * R3 * R4)
                    - m * m * (ccc * R1 * R3 * R3 + ccc * R3 * R3 * R4)
                    + m * (ccc * R1 * R3 * R3 + ccc * R3 * R3 * R4)
                    + t * ccc * R1 * R3 * R4 - t * m * ccc * R1 * R3 * R4 + t * l * ccc * R1 * R2 * R4;
    const double a0 = 1.0;
    const double a1 = (C1 * R1 + C1 * R3 + C2 * R3 + C2 * R4 + C3 * R4) + m * C3 * R3 + l * (C1 * R2 + C2 * R2);
    const double a2 = m * (C1 * C3 * R1 * R3 - C2 * C3 * R3 * R4 + C1 * C3 * R3 * R3 + C2 * C3 * R3 * R3)
                    + l * m * (C1 * C3 * R2 * R3 + C2 * C3 * R2 * R3)
                    - m * m * (C1 * C3 * R3 * R3 + C2 * C3 * R3 * R3)
                    + l * (C1 * C2 * R2 * R4 + C1 * C2 * R1 * R2 + C1 * C3 * R2 * R4 + C2 * C3 * R2 * R4)
                    + (C1 * C2 * R1 * R4 + C1 * C3 * R1 * R4 + C1 * C2 * R3 * R4 + C1 * C2 * R1 * R3 + C1 * C3 * R3 * R4 + C2 * C3 * R3 * R4);
    const double a3 = l * m * (ccc * R1 * R2 * R3 + ccc * R2 * R3 * R4)
                    - m * m * (ccc * R1 * R3 * R3 + ccc * R3 * R3 * R4)
                    + m * (ccc * R3 * R3 * R4 + ccc * R1 * R3 * R3 - ccc * R1 * R3 * R4)
                    + l * ccc * R1 * R2 * R4 + ccc * R1 * R3 * R4;

    /* Bilinear transform. */
    const double c = 2.0 * fs, c2 = c * c, c3 = c2 * c;
    const double B0 = -b1 * c - b2 * c2 - b3 * c3;
    const double B1 = -b1 * c + b2 * c2 + 3.0 * b3 * c3;
    const double B2 =  b1 * c + b2 * c2 - 3.0 * b3 * c3;
    const double B3 =  b1 * c - b2 * c2 + b3 * c3;
    const double A0 = -a0 - a1 * c - a2 * c2 - a3 * c3;
    const double A1 = -3.0 * a0 - a1 * c + a2 * c2 + 3.0 * a3 * c3;
    const double A2 = -3.0 * a0 + a1 * c + a2 * c2 - 3.0 * a3 * c3;
    const double A3 = -a0 + a1 * c - a2 * c2 + a3 * c3;

    out.b[0] = B0 / A0; out.b[1] = B1 / A0; out.b[2] = B2 / A0; out.b[3] = B3 / A0;
    out.a[0] = 1.0;     out.a[1] = A1 / A0; out.a[2] = A2 / A0; out.a[3] = A3 / A0;
}

/* ── Amp ───────────────────────────────────────────────────────────── */

void AmpChannel::Reset()
{
    up_.Reset();
    even_.Reset();
    odd_.Reset();
    ts_[0] = ts_[1] = ts_[2] = 0.0;
    lp_bright_ = hp_pre_ = hp_c1_ = hp_c2_ = lp_post_ = hp_out_ = lp_pres_ = sag_ = 0.0f;
    lp_m1_ = lp_m2_ = 0.0f;
    for (int i = 0; i < 4; ++i) { ax_[i] = 0.0f; af_[i] = TanhInt(0.0f); }
}

void AmpChannel::Prime(const AmpShared& s)
{
    /* With no signal the clippers sit at their bias, not at zero. */
    ax_[0] = s.bias2; af_[0] = TanhInt(s.bias2);
    ax_[1] = s.bias3; af_[1] = TanhInt(s.bias3);
    ax_[3] = s.bias1; af_[3] = TanhInt(s.bias1);
}

void AmpChannel::Process(float* x, size_t n, const AmpShared& s)
{
    double t0 = ts_[0], t1 = ts_[1], t2 = ts_[2];
    float lp_bright = lp_bright_, hp_pre = hp_pre_, hp_c1 = hp_c1_, hp_c2 = hp_c2_;
    float lp_post = lp_post_, hp_out = hp_out_, lp_pres = lp_pres_, sag = sag_;
    float lp_m1 = lp_m1_, lp_m2 = lp_m2_;
    float drive = s.drive;
    const double tb0 = s.tone.b[0], tb1 = s.tone.b[1], tb2 = s.tone.b[2], tb3 = s.tone.b[3];
    const double ta1 = s.tone.a[1], ta2 = s.tone.a[2], ta3 = s.tone.a[3];

    auto stack = [&](float v) __attribute__((always_inline)) -> float {
        const double in = v;
        const double y = tb0 * in + t0;
        t0 = tb1 * in - ta1 * y + t1;
        t1 = tb2 * in - ta2 * y + t2;
        t2 = tb3 * in - ta3 * y;
        return (float)y * s.stack_makeup;
    };

    auto chain = [&](float v) __attribute__((always_inline)) -> float {
        /* First valve. */
        v = FastTanh(v + s.bias1) - s.off1;
        if (s.stack_first) v = stack(v);

        /* Bright cap across the volume control, then the control. */
        lp_bright += s.a_bright * (v - lp_bright);
        v += s.k_bright * (v - lp_bright);
        v *= drive;
        drive += s.drive_step;

        /* Second and third valves, with their coupling caps. */
        hp_pre += s.a_pre * (v - hp_pre);
        lp_m1 += s.a_miller * (v - hp_pre - lp_m1);
        v = ClipAdaa(lp_m1 + s.bias2, ax_[0], af_[0]) - s.off2;
        hp_c1 += s.a_couple * (v - hp_c1);
        lp_m2 += s.a_miller * ((v - hp_c1) * s.g23 - lp_m2);
        v = ClipAdaa(lp_m2 + s.bias3, ax_[1], af_[1]) - s.off3;
        hp_c2 += s.a_couple * (v - hp_c2);
        v -= hp_c2;

        if (!s.stack_first) v = stack(v);
        lp_post += s.a_post * (v - lp_post);
        v = lp_post;

        /* Power stage: the supply sags under sustained load. */
        const float mag = v < 0.0f ? -v : v;
        sag += (mag > sag ? s.a_sag_up : s.a_sag_dn) * (mag - sag);
        v = ClipAdaa(v * s.pa_gain / (1.0f + s.sag * sag), ax_[2], af_[2]);

        /* Output transformer low end, presence. */
        hp_out += s.a_out_hp * (v - hp_out);
        v -= hp_out;
        lp_pres += s.a_pres * (v - lp_pres);
        v += s.k_pres * (v - lp_pres);

        return v;
    };

    for (size_t i = 0; i < n; ++i)
    {
        /* Up: the even sample is the input itself (delayed to the filter's
         * centre), the odd one is interpolated. */
        up_.Push(x[i]);
        const float* h = up_.Head();
        even_.Push(chain(h[kHbCenter] * s.in_gain));
        odd_.Push(chain(2.0f * Dot(h, s.hb, kHbTaps) * s.in_gain));
        /* Down. */
        x[i] = (Dot(even_.Head(), s.hb, kHbTaps) + 0.5f * odd_.Head()[kHbCenter]) * s.out_trim;
    }

    /* Keep the filter states out of the denormal range. */
    auto tidy = [](float v) { return (v > -1e-20f && v < 1e-20f) ? 0.0f : v; };
    ts_[0] = (std::fabs(t0) < 1e-30) ? 0.0 : t0;
    ts_[1] = (std::fabs(t1) < 1e-30) ? 0.0 : t1;
    ts_[2] = (std::fabs(t2) < 1e-30) ? 0.0 : t2;
    lp_bright_ = tidy(lp_bright); hp_pre_ = tidy(hp_pre); hp_c1_ = tidy(hp_c1); hp_c2_ = tidy(hp_c2);
    lp_post_ = tidy(lp_post); hp_out_ = tidy(hp_out); lp_pres_ = tidy(lp_pres); sag_ = tidy(sag);
    lp_m1_ = tidy(lp_m1); lp_m2_ = tidy(lp_m2);
}

/* ── Cab ───────────────────────────────────────────────────────────── */

void CabChannel::Reset()
{
    dec_.Reset();
    conv_.Reset();
    int_.Reset();
    odd_ = false;
    held_ = 0.0f;
}

void CabChannel::Process(float* x, size_t n, const float* ir, const float* hb)
{
    for (size_t i = 0; i < n; ++i)
    {
        dec_.Push(x[i]);
        if (odd_)
        {
            conv_.Push(HalfbandDown(dec_.Head(), hb, kHbTaps));
            int_.Push(Dot(conv_.Head(), ir, kCabTaps));
            const float* h = int_.Head();
            x[i]  = h[kHbCenter];
            held_ = 2.0f * Dot(h, hb, kHbTaps);
        }
        else
        {
            x[i] = held_;
        }
        odd_ = !odd_;
    }
}

/* ── Room ──────────────────────────────────────────────────────────── */

namespace {
struct RoomShape { float er_ms[6]; float er_ms_r[6]; float line_ms[4]; float rt60; float damp_hz; };
const RoomShape kRooms[kRoomCount] = {
    {{3.1f, 5.3f, 8.9f, 12.7f, 17.9f, 23.3f}, {3.7f, 6.1f, 9.7f, 13.9f, 19.1f, 25.1f}, {19.3f, 23.9f, 29.3f, 34.1f}, 0.28f, 5200.0f},
    {{5.9f, 9.7f, 15.1f, 22.3f, 30.7f, 39.1f}, {6.7f, 11.3f, 16.9f, 24.1f, 33.1f, 42.3f}, {31.1f, 37.9f, 46.3f, 55.7f}, 0.55f, 4400.0f},
    {{8.3f, 14.9f, 23.3f, 34.7f, 47.9f, 61.3f}, {9.7f, 16.7f, 26.3f, 37.9f, 52.1f, 66.7f}, {47.3f, 58.9f, 70.1f, 83.3f}, 1.00f, 3600.0f},
};
const float kErGain[6] = {0.80f, -0.62f, 0.50f, -0.40f, 0.31f, -0.24f};
} // namespace

void Room::Init(float sr, float* mem)
{
    sr_ = sr;
    er_ = mem;
    for (int i = 0; i < 4; ++i) fdn_[i] = mem + (size_t)(i + 1) * kLine;
    in_hp_a_ = OnePole(140.0f, sr);
    std::memset(er_, 0, kMemFloats * sizeof(float));
    Clear();
    clear_pos_ = kMemFloats;
    SetSize(kRoomSmall);
}

void Room::Clear()
{
    if (er_ == nullptr) return;
    clear_pos_ = 0;
    amt_ = 0.0f;
    for (float& d : damp_) d = 0.0f;
    er_lp_l_ = er_lp_r_ = in_hp_ = 0.0f;
}

void Room::SetSize(int size)
{
    size = size < 0 ? 0 : (size >= kRoomCount ? kRoomCount - 1 : size);
    const RoomShape& r = kRooms[size];
    auto samples = [&](float ms) {
        int v = (int)(ms * 0.001f * sr_);
        return v < 1 ? 1 : (v > kLine - 2 ? kLine - 2 : v);
    };
    for (int i = 0; i < 6; ++i)
    {
        tap_l_[i] = samples(r.er_ms[i]);
        tap_r_[i] = samples(r.er_ms_r[i]);
    }
    for (int i = 0; i < 4; ++i)
    {
        len_[i] = samples(r.line_ms[i]);
        g_[i] = std::pow(10.0f, -3.0f * (float)len_[i] / (r.rt60 * sr_));
    }
    damp_a_ = OnePole(r.damp_hz, sr_);
    er_a_   = OnePole(r.damp_hz * 1.3f, sr_);
}

void Room::Process(float* l, float* r, size_t n, float amount)
{
    if (er_ == nullptr) return;
    if (Clearing())
    {
        const size_t m = (kMemFloats - clear_pos_ < kClearSlice) ? kMemFloats - clear_pos_ : kClearSlice;
        std::memset(er_ + clear_pos_, 0, m * sizeof(float));
        clear_pos_ += m;
        return;                                   /* silent until empty */
    }
    const float target = Clamp(amount, 0.0f, 1.0f);
    const float wet_to = target * target * 1.4f;
    if (wet_to < 1e-5f && amt_ < 1e-5f)
    {
        /* Dry: keep the lines fed with silence so stale sound never returns. */
        const int mask = kLine - 1;
        for (size_t i = 0; i < n; ++i)
        {
            er_[w_] = 0.0f;
            for (int k = 0; k < 4; ++k) fdn_[k][w_] = 0.0f;
            w_ = (w_ + 1) & mask;
        }
        amt_ = 0.0f;
        for (float& d : damp_) d = 0.0f;
        er_lp_l_ = er_lp_r_ = in_hp_ = 0.0f;
        return;
    }
    const float step = (wet_to - amt_) / (float)n;
    const int mask = kLine - 1;
    for (size_t i = 0; i < n; ++i)
    {
        amt_ += step;
        const float in = 0.5f * (l[i] + r[i]);
        in_hp_ += in_hp_a_ * (in - in_hp_);
        er_[w_] = in - in_hp_;

        float el = 0.0f, er = 0.0f;
        for (int k = 0; k < 6; ++k)
        {
            el += kErGain[k] * er_[(w_ - tap_l_[k]) & mask];
            er += kErGain[k] * er_[(w_ - tap_r_[k]) & mask];
        }
        er_lp_l_ += er_a_ * (el - er_lp_l_);
        er_lp_r_ += er_a_ * (er - er_lp_r_);

        float d[4];
        float sum = 0.0f;
        for (int k = 0; k < 4; ++k)
        {
            const float v = fdn_[k][(w_ - len_[k]) & mask];
            damp_[k] += damp_a_ * (v - damp_[k]);
            d[k] = damp_[k] * g_[k];
            sum += d[k];
        }
        sum *= 0.5f;                              /* Householder mix */
        const float feed = 0.35f * (er_lp_l_ + er_lp_r_);
        for (int k = 0; k < 4; ++k) fdn_[k][w_] = d[k] - sum + feed;

        l[i] += amt_ * (0.55f * er_lp_l_ + 0.5f * (d[0] - d[2]));
        r[i] += amt_ * (0.55f * er_lp_r_ + 0.5f * (d[1] - d[3]));
        w_ = (w_ + 1) & mask;
    }
    for (float& v : damp_) if (v > -1e-20f && v < 1e-20f) v = 0.0f;
}

/* ── Engine ────────────────────────────────────────────────────────── */

void Engine::Init(float sample_rate, float* mem)
{
    sr_ = sample_rate;

    /* The half-band filter (Kaiser-windowed sinc at a quarter of the higher
     * rate): odd taps only, scaled so the whole filter has unity gain. */
    {
        const double mid = 2.0 * kHbCenter;              /* 24: odd offsets -23..+23 */
        const double beta = 7.0, i0b = BesselI0(beta);
        double sum = 0.0;
        for (int k = 0; k < kHbTaps; ++k)
        {
            const double t = (2 * k + 1) - mid;            /* odd offset from the centre */
            const double r = t / (mid + 1.0);              /* Kaiser over 49 taps */
            const double w = BesselI0(beta * std::sqrt(1.0 - r * r)) / i0b;
            const double v = std::sin(0.5 * M_PI * t) / (M_PI * t) * w;
            hb_[k] = (float)v;
            sum += v;
        }
        for (int k = 0; k < kHbTaps; ++k) hb_[k] = (float)(hb_[k] * 0.5 / sum);
    }

    room_.Init(sample_rate, mem);
    ir_table_ = mem + Room::kMemFloats;
    for (int a = 0; a < kAmpCount; ++a)
        for (int c = 0; c < kCabCount; ++c)
            SynthCab(a, c, ir_table_ + (size_t)(a * kCabCount + c) * kCabTaps);

    shared_.hb = hb_;
    first_ = true;
    fade_ = 0.0f;
    switching_ = false;
    in_peak_ = out_peak_ = 0.0f;
}

void Engine::SetCabIr(int amp, int cab, const float* taps)
{
    if (ir_table_ == nullptr || taps == nullptr) return;
    if (amp < 0 || amp >= kAmpCount || cab < 0 || cab >= kCabCount) return;
    std::memcpy(ir_table_ + (size_t)(amp * kCabCount + cab) * kCabTaps, taps, kCabTaps * sizeof(float));
    if (!first_ && amp == live_.amp && cab == live_.cab) std::memcpy(ir_, taps, sizeof(ir_));
}

void Engine::Set(const Params& p)
{
    p_ = p;
    p_.amp       = p.amp < 0 ? 0 : (p.amp >= kAmpCount ? kAmpCount - 1 : p.amp);
    p_.cab       = p.cab < 0 ? 0 : (p.cab >= kCabCount ? kCabCount - 1 : p.cab);
    p_.room_size = p.room_size < 0 ? 0 : (p.room_size >= kRoomCount ? kRoomCount - 1 : p.room_size);
    p_.stage     = p.stage < 0 ? 0 : (p.stage >= kStageCount ? kStageCount - 1 : p.stage);
    p_.input     = p.input < 0 ? 0 : (p.input >= kInputCount ? kInputCount - 1 : p.input);
    p_.drive  = Clamp(p.drive, 0.0f, 1.0f);
    p_.level  = Clamp(p.level, 0.0f, 1.0f);
    p_.bass   = Clamp(p.bass, 0.0f, 1.0f);
    p_.middle = Clamp(p.middle, 0.0f, 1.0f);
    p_.treble = Clamp(p.treble, 0.0f, 1.0f);
    p_.room   = Clamp(p.room, 0.0f, 1.0f);
    p_.input_gain_db = Clamp(p.input_gain_db, 0.0f, 30.0f);
}

void Engine::ApplySelection()
{
    const bool room_changed = first_ || live_.room_size != p_.room_size;
    live_.amp = p_.amp;
    live_.cab = p_.cab;
    live_.room_size = p_.room_size;
    live_.stage = p_.stage;
    live_.input = p_.input;
    live_.bypass = p_.bypass;

    std::memcpy(ir_, ir_table_ + (size_t)(live_.amp * kCabCount + live_.cab) * kCabTaps, sizeof(ir_));
    for (AmpChannel& a : amp_) a.Reset();
    for (CabChannel& c : cab_) c.Reset();
    if (room_changed) room_.SetSize(live_.room_size);
    room_.Clear();

    const Voicing& v = kVoice[live_.amp];
    const float os = sr_ * (float)AmpChannel::kOver;
    AmpShared& s = shared_;
    s.stack_first = v.stack_first;
    s.in_gain = v.pre;
    s.bias1 = v.bias1; s.bias2 = v.bias2; s.bias3 = v.bias3;
    s.off1 = FastTanh(v.bias1); s.off2 = FastTanh(v.bias2); s.off3 = FastTanh(v.bias3);
    s.g23 = v.g23;
    s.stack_makeup = v.stack_makeup;
    s.a_bright = OnePole(v.bright_hz, os);
    s.a_pre    = OnePole(v.pre_hp, os);
    s.a_couple = OnePole(v.couple_hp, os);
    s.a_post   = OnePole(v.post_lp, os);
    s.a_miller = OnePole(14000.0f, os);
    s.pa_gain  = v.pa_gain;
    s.sag      = v.sag;
    s.a_sag_up = OnePole(40.0f, os);
    s.a_sag_dn = OnePole(6.0f, os);
    s.a_out_hp = OnePole(v.out_hp, os);
    s.a_pres   = OnePole(v.pres_hz, os);
    s.k_pres   = std::pow(10.0f, v.pres_db / 20.0f) - 1.0f;
    s.out_trim = v.trim;

    for (AmpChannel& a : amp_) a.Prime(s);
    tone_b_ = tone_m_ = tone_t_ = -1.0f;      /* force a redesign */
    drive_now_ = -1.0f;
    first_ = false;
}

void Engine::UpdateShared(size_t n)
{
    const Voicing& v = kVoice[live_.amp];
    AmpShared& s = shared_;

    /* Tone controls glide a little, and the stack is only redrawn when
     * they have actually moved. */
    auto glide = [](float& now, float to) {
        if (now < 0.0f) { now = to; return true; }
        const float d = to - now;
        if (d > -0.0015f && d < 0.0015f) return false;
        now += 0.35f * d;
        return true;
    };
    bool moved = glide(tone_b_, p_.bass);
    moved = glide(tone_m_, p_.middle) || moved;
    moved = glide(tone_t_, p_.treble) || moved;
    if (moved) DesignToneStack(live_.amp, tone_b_, tone_m_, tone_t_, (double)sr_ * AmpChannel::kOver, s.tone);

    /* Drive: even steps of gain along the knob; the bright cap fades out
     * as it comes up, as it does across a real volume pot. */
    const float target = v.drive_lo * std::pow(v.drive_hi / v.drive_lo, p_.drive);
    if (drive_now_ < 0.0f) drive_now_ = target;
    s.drive = drive_now_;
    s.drive_step = (target - drive_now_) / (float)(n * AmpChannel::kOver);
    drive_now_ = target;
    s.k_bright = (std::pow(10.0f, v.bright_db / 20.0f) - 1.0f) * (1.0f - p_.drive) * (1.0f - p_.drive);
}

void Engine::Process(const float* in_l, const float* in_r, float* out_l, float* out_r, size_t n)
{
    if (n == 0) return;
    if (n > kMaxBlock) n = kMaxBlock;
    if (first_) { ApplySelection(); }

    const bool differs = live_.amp != p_.amp || live_.cab != p_.cab || live_.room_size != p_.room_size
                      || live_.stage != p_.stage || live_.input != p_.input || live_.bypass != p_.bypass;
    if (differs) switching_ = true;

    float a[kMaxBlock], b[kMaxBlock];
    const bool stereo = live_.input == kInStereo;

    /* Input: mode, gain, meter. */
    const float gain_to = std::pow(10.0f, p_.input_gain_db / 20.0f);
    const float gain_step = (gain_to - in_gain_now_) / (float)n;
    float peak = 0.0f;
    if (live_.bypass)
    {
        for (size_t i = 0; i < n; ++i) { a[i] = in_l[i]; b[i] = in_r[i]; }
        in_gain_now_ = gain_to;
    }
    else
    {
        for (size_t i = 0; i < n; ++i)
        {
            in_gain_now_ += gain_step;
            float l = in_l[i], r = in_r[i];
            if (live_.input == kInMonoLeft) r = l;
            else if (live_.input == kInSum) l = r = 0.5f * (l + r);
            a[i] = l * in_gain_now_;
            b[i] = r * in_gain_now_;
            const float m = std::fabs(a[i]) > std::fabs(b[i]) ? std::fabs(a[i]) : std::fabs(b[i]);
            if (m > peak) peak = m;
        }
    }
    in_peak_ = in_peak_ * 0.985f;
    if (peak > in_peak_) in_peak_ = peak;

    float level_to = 1.0f;
    if (!live_.bypass)
    {
        if (live_.stage != kStageCabOnly)
        {
            UpdateShared(n);
            amp_[0].Process(a, n, shared_);
            if (stereo) amp_[1].Process(b, n, shared_);
        }
        if (live_.stage != kStageAmpOnly)
        {
            cab_[0].Process(a, n, ir_, hb_);
            if (stereo) cab_[1].Process(b, n, ir_, hb_);
        }
        if (!stereo) std::memcpy(b, a, n * sizeof(float));
        room_.Process(a, b, n, p_.room);
        level_to = p_.level * p_.level * 2.0f;
    }

    /* Level and the switching fade. */
    const float level_step = (level_to - level_now_) / (float)n;
    const float fade_step = 1.0f / (0.004f * sr_);
    float out_peak = 0.0f;
    for (size_t i = 0; i < n; ++i)
    {
        level_now_ += level_step;
        fade_ += switching_ ? -fade_step : fade_step;
        fade_ = fade_ < 0.0f ? 0.0f : (fade_ > 1.0f ? 1.0f : fade_);
        const float g = level_now_ * fade_ * fade_ * (3.0f - 2.0f * fade_);
        float l = a[i] * g, r = b[i] * g;
        if (!live_.bypass) { l = SoftLimit(l); r = SoftLimit(r); }
        out_l[i] = l;
        out_r[i] = r;
        const float m = std::fabs(l) > std::fabs(r) ? std::fabs(l) : std::fabs(r);
        if (m > out_peak) out_peak = m;
    }
    out_peak_ = out_peak_ * 0.985f;
    if (out_peak > out_peak_) out_peak_ = out_peak;

    if (switching_ && fade_ <= 0.0f)
    {
        ApplySelection();
        level_now_ = live_.bypass ? 1.0f : p_.level * p_.level * 2.0f;
        switching_ = false;
    }
}

} // namespace rackstack
