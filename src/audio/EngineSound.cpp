#include "audio/EngineSound.h"

#include <SFML/Audio/PlaybackDevice.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>

namespace audio {
namespace {

constexpr float kHotSound = 480.0f;   // m/s in exhaust gas around 800 K
constexpr float kPi       = 3.14159265358979323846f;

// Asymmetric saturation. A real exhaust steepens the front of a pressure pulse
// far more than its back, and that asymmetry is a large part of why an engine
// sounds hard rather than like a filtered buzz.
inline float saturate(float x) {
    const float k = x > 0.0f ? 1.0f : 1.6f;
    const float y = x * k;
    return (y / (1.0f + std::abs(y))) / k;
}

} // namespace

// ---------------------------------------------------------------------------
void Waveguide::init(float lengthMetres, float sampleRate, float openReflect,
                     float closedReflect, float wallDamping) {
    const std::size_t n = std::max<std::size_t>(
        4, static_cast<std::size_t>(lengthMetres / kHotSound * sampleRate));
    m_fwd.assign(n, 0.0f);
    m_bwd.assign(n, 0.0f);
    m_i = 0;
    m_openReflect   = openReflect;
    m_closedReflect = closedReflect;
    m_wall          = wallDamping;
    m_lpOpen = m_lpWall = 0.0f;
}

void Waveguide::reset() {
    std::fill(m_fwd.begin(), m_fwd.end(), 0.0f);
    std::fill(m_bwd.begin(), m_bwd.end(), 0.0f);
    m_lpOpen = m_lpWall = 0.0f;
}

float Waveguide::tick(float in) {
    const float atOpen   = m_fwd[m_i];   // wave arriving at the open end
    const float atClosed = m_bwd[m_i];   // reflection arriving back at the port

    // The open end is not a mirror: high frequencies radiate away, low ones
    // bounce. One pole on the reflected wave stands in for that radiation
    // impedance.
    m_lpOpen += 0.45f * (atOpen - m_lpOpen);
    const float reflected = m_openReflect * m_lpOpen;

    // Wall losses on the return traverse, so a long pipe goes dull instead of
    // ringing like a comb filter. This is most of the difference between a
    // waveguide that sounds like a pipe and one that sounds like a toy.
    m_lpWall += m_wall * (atClosed - m_lpWall);

    m_bwd[m_i] = reflected;
    m_fwd[m_i] = in + m_closedReflect * m_lpWall;
    m_i = (m_i + 1) % m_fwd.size();

    return atOpen - reflected;   // what leaves the pipe
}

// ---------------------------------------------------------------------------
void SVF::set(float cutoffHz, float q, float sampleRate) {
    // Chamberlin topology: stable while damp < 2 - f, so the damping is
    // clamped against the tuning rather than trusted.
    m_f = 2.0f * std::sin(kPi * std::min(cutoffHz, sampleRate * 0.45f) / sampleRate);
    m_damp = std::clamp(1.0f / std::max(q, 0.25f), 0.05f, 1.9f - m_f);
}

float SVF::band(float in) {
    m_lo += m_f * m_bp;
    const float hi = in - m_lo - m_damp * m_bp;
    m_bp += m_f * hi;
    return m_bp;
}

float SVF::low(float in) {
    m_lo += m_f * m_bp;
    const float hi = in - m_lo - m_damp * m_bp;
    m_bp += m_f * hi;
    return m_lo;
}

// ---------------------------------------------------------------------------
void Synth::init(const sim::EngineParams& p, float sampleRate) {
    m_cylCount  = std::min(kMaxCyl, static_cast<std::size_t>(std::max(1, p.cylinders)));
    m_bankCount = std::min(kMaxBanks, static_cast<std::size_t>(std::max(1, p.banks)));

    // The primary is the pipe between the port and the collector. Its length
    // comes from the header, and the spread between cylinders comes from the
    // header style: equal-length tubes stack their pulses into one note, a log
    // manifold smears them, and that smear is the sound of the layout.
    const float base = std::max(0.22f, static_cast<float>(p.exhaustRunner.length) * 1.9f);
    for (std::size_t i = 0; i < m_cylCount; ++i) {
        const float spread = static_cast<float>(p.primaryMismatch) *
                             (static_cast<float>(i % 4) - 1.5f) * 0.5f;
        m_primary[i].init(std::max(0.15f, base * (1.0f + spread)), sampleRate,
                          -0.40f, 0.52f, 0.42f);
        m_primaryGain[i] = 0.94f + 0.03f * static_cast<float>(i % 3);
        m_bank[i] = i < p.cylinderBank.size()
                  ? std::clamp(p.cylinderBank[i], 0, static_cast<int>(m_bankCount) - 1)
                  : 0;
        m_runnerDcIn[i] = m_runnerDcOut[i] = 0.0f;
        m_lastIntakeLift[i] = m_lastExhaustLift[i] = m_lastBurn[i] = m_lastKnock[i] = 0.0f;
    }

    const float collectorLen = std::clamp(
        0.55f + static_cast<float>(p.collectorVolume) * 300.0f, 0.30f, 2.20f);
    for (std::size_t b = 0; b < m_bankCount; ++b)
        m_collector[b].init(collectorLen * (1.0f + 0.04f * static_cast<float>(b)),
                            sampleRate, -0.42f, 0.52f, 0.34f);

    m_tailpipe.init(std::max(0.15f, static_cast<float>(p.tailLength)), sampleRate,
                    -0.34f, 0.48f, 0.26f);
    m_intakePipe.init(std::clamp(static_cast<float>(p.intakeRunner.length) + 0.10f,
                                 0.15f, 0.90f), sampleRate, -0.60f, 0.85f, 0.50f);

    m_mufflerCoef = std::clamp(static_cast<float>(p.mufflerDamping), 0.05f, 0.90f);
    m_loudness    = std::clamp(static_cast<float>(p.exhaustLoudness), 0.2f, 2.0f);

    // Bigger bores ring lower: the block is what the combustion event shakes.
    const float thump = std::clamp(320.0f * 0.086f / static_cast<float>(p.bore),
                                   140.0f, 700.0f);
    m_valveFilter.set(3200.0f, 1.4f, sampleRate);
    m_whirrFilter.set(1800.0f, 0.8f, sampleRate);
    m_thumpFilter.set(thump, 1.1f, sampleRate);
    m_knockFilter.set(5600.0f, 3.0f, sampleRate);
    m_grindFilter.set(2900.0f, 5.0f, sampleRate);
    m_sampleRate = sampleRate;
    m_intakeVoice.set(900.0f, 0.9f, sampleRate);

    m_muffler1 = m_muffler2 = m_radPrev = 0.0f;
    m_intakeDcIn = m_intakeDcOut = m_dcPrevIn = m_dcPrevOut = 0.0f;
}

float Synth::noise() {
    m_rng ^= m_rng << 13; m_rng ^= m_rng >> 17; m_rng ^= m_rng << 5;
    return static_cast<float>(static_cast<std::int32_t>(m_rng)) * (1.0f / 2147483648.0f);
}

void Synth::step(const sim::Engine& engine, float gain, float& left, float& right) {
    const auto& cyls = engine.cylinders();
    const float rpm = static_cast<float>(engine.rpm());
    const float speedFactor = std::clamp(rpm / 6000.0f, 0.0f, 1.4f);
    const std::size_t nCyl = std::min(m_cylCount, cyls.size());

    // ---- Exhaust: one primary per cylinder, summed within its own bank ------
    float bankIn[kMaxBanks] = {0.0f, 0.0f, 0.0f, 0.0f};
    float drive = 0.0f;
    for (std::size_t i = 0; i < nCyl; ++i) {
        const float raw = static_cast<float>(engine.exhaustRunnerGauge(i)) * 1.0e-4f;
        const float src = raw - m_runnerDcIn[i] + 0.9985f * m_runnerDcOut[i];
        m_runnerDcIn[i]  = raw;
        m_runnerDcOut[i] = src;
        const float out = m_primaryGain[i] * m_primary[i].tick(src);
        bankIn[m_bank[i] % kMaxBanks] += out;
        drive += out;

        // ---- Mechanical events ---------------------------------------------
        const sim::Cylinder& c = cyls[i];
        const float il = static_cast<float>(c.intakeLift);
        const float el = static_cast<float>(c.exhaustLift);
        // A valve seating is an impact, and impact energy goes with the square
        // of closing speed, so the clatter grows with engine speed.
        if (m_lastIntakeLift[i] > 1.0e-5f && il <= 1.0e-5f)
            m_valveBurst.trigger(0.05f + 0.22f * speedFactor, 0.9965f);
        if (m_lastExhaustLift[i] > 1.0e-5f && el <= 1.0e-5f)
            m_valveBurst.trigger(0.06f + 0.26f * speedFactor, 0.9962f);
        m_lastIntakeLift[i]  = il;
        m_lastExhaustLift[i] = el;

        // The pressure rise of combustion shakes the whole block, and that is
        // most of what you hear standing next to an idling engine.
        const float burn = static_cast<float>(c.burnFraction);
        if (burn > 0.02f && m_lastBurn[i] <= 0.02f)
            m_combustionBurst.trigger(0.35f, 0.9988f);
        m_lastBurn[i] = burn;

        // Detonation is not a louder combustion event, it is a different one:
        // a hard, bright ring as the end gas goes off against the chamber.
        const float knock = static_cast<float>(c.knockShock);
        // Scaled by how much charge actually went off, so trace detonation is a
        // tick rather than a hammer.
        if (knock > 0.05f && m_lastKnock[i] <= 0.05f)
            m_knockBurst.trigger(0.06f + 0.80f * knock * knock, 0.9975f);
        m_lastKnock[i] = knock;
    }

    float exhaust = 0.0f;
    for (std::size_t b = 0; b < m_bankCount; ++b)
        exhaust += m_collector[b].tick(bankIn[b] * 0.5f);

    // Muffler: two cascaded poles, then the tailpipe's own resonance.
    m_muffler1 += m_mufflerCoef * (exhaust - m_muffler1);
    m_muffler2 += m_mufflerCoef * (m_muffler1 - m_muffler2);
    float x = m_tailpipe.tick(m_muffler2);

    // Radiation from an open pipe follows the rate of change of the wave rather
    // than the wave itself. Mixing in some of that derivative is what puts the
    // crack into the note.
    const float diff = x - m_radPrev;
    m_radPrev = x;
    x = x + 0.9f * diff;

    // ---- Intake -------------------------------------------------------------
    // Only the fluctuation radiates. The manifold sits 80 kPa below ambient on
    // a closed throttle, and feeding that standing offset in as signal made the
    // engine get *louder* when you lifted off.
    const float rawIntake = static_cast<float>(engine.intakeGauge()) * 0.45e-4f;
    const float intakeAc = rawIntake - m_intakeDcIn + 0.995f * m_intakeDcOut;
    m_intakeDcIn  = rawIntake;
    m_intakeDcOut = intakeAc;
    float intake = m_intakePipe.tick(intakeAc);
    intake = m_intakeVoice.band(intake) * 1.4f;

    // ---- Mechanical layer ---------------------------------------------------
    const float n = noise();
    const float valves = m_valveFilter.band(m_valveBurst.tick(n));
    const float thump  = m_thumpFilter.band(m_combustionBurst.tick(n));
    const float det    = m_knockFilter.band(m_knockBurst.tick(n));
    const float whirr  = m_whirrFilter.band(n) * 0.012f * speedFactor;
    // A refused change: dog teeth skating over each other, a bright metallic
    // rasp chopped at the rate the teeth pass, which follows the shaft speed.
    float grind = 0.0f;
    if (const float g = static_cast<float>(engine.drivetrain().grind()); g > 0.0f) {
        const float toothHz = std::max(rpm, 600.0f) / 60.0f * 7.0f;
        m_grindPhase += toothHz / m_sampleRate;
        if (m_grindPhase >= 1.0f) m_grindPhase -= 1.0f;
        const float chop = m_grindPhase < 0.35f ? 1.0f : 0.25f;
        grind = m_grindFilter.band(n) * chop * g * g;
    }

    // ---- Level --------------------------------------------------------------
    // Collector pulses really are ~50x stronger at full load than at idle. Left
    // alone that is unlistenable; driven hard into the saturator to compensate,
    // it becomes a constant buzz instead. So the level is set feed-forward from
    // a slow estimate of the pulse size in Pa, tapered by a quarter power:
    // about 26 dB of the range survives, and peaks stay just under the
    // saturator except at full load, where a little compression is what an
    // exhaust does anyway.
    // The estimate follows what actually drives the pipes - the summed primary
    // output - rather than the collector's absolute pressure, most of which is
    // steady backpressure and radiates nothing.
    m_level += (std::abs(drive) - m_level) * 2.5e-5f;   // ~1 s window
    const float taper = std::clamp(0.105f * std::pow(std::max(m_level, 1.0e-4f), -0.25f),
                                   0.02f, 6.0f);

    float body = x * taper * m_loudness;

    // Block the standing pressure offset: only the fluctuation radiates.
    const float dc = body - m_dcPrevIn + 0.997f * m_dcPrevOut;
    m_dcPrevIn  = body;
    m_dcPrevOut = dc;
    body = saturate(dc);

    const float mono = body + valves * 0.10f + thump * 0.17f + det * 0.22f +
                       whirr * 0.35f + intake * 0.10f + grind * 0.55f;

    // ---- Stereo -------------------------------------------------------------
    // The tailpipe is behind and to one side, the intake ahead of the other
    // ear; a fraction of a millisecond of delay is enough to open it up.
    m_widthDelay[m_widthIndex] = mono;
    const std::size_t tapIdx = (m_widthIndex + 64 - 18) % 64;
    const float delayed = m_widthDelay[tapIdx];
    m_widthIndex = (m_widthIndex + 1) % 64;

    left  = std::clamp((mono * 0.78f + delayed * 0.22f + intake * 0.22f) * gain, -1.0f, 1.0f);
    right = std::clamp((mono * 0.94f + delayed * 0.06f - intake * 0.10f) * gain, -1.0f, 1.0f);
}

// ---------------------------------------------------------------------------
EngineSound::EngineSound(sim::Engine& engine) : m_engine(engine) {
    // Match the device's own rate so the backend never has to resample: a
    // fixed-rate stream on a device that natively runs at a different rate
    // (e.g. 44100 on a 48000 device, a very common mismatch on macOS) forces
    // an on-the-fly resample on a non-integer ratio, which is audible as
    // crackle that worsens as the signal's frequency content rises with rpm.
    if (const auto rate = sf::PlaybackDevice::getDeviceSampleRate())
        m_sampleRate = *rate;

    m_buffer.resize(kChunk * 2);        // stereo, interleaved
    m_ring.assign(kRingFrames * 2, 0);
    m_synth.init(engine.params(), static_cast<float>(m_sampleRate));
    for (auto& s : m_scope) s.store(0.0f, std::memory_order_relaxed);
    initialize(2, m_sampleRate, {sf::SoundChannel::FrontLeft, sf::SoundChannel::FrontRight});

    // Started last, once everything it touches (m_ring, m_synth, m_engine...)
    // is already fully constructed.
    m_worker = std::thread(&EngineSound::workerLoop, this);
}

EngineSound::~EngineSound() {
    stop();   // make sure the backend won't call onGetData/onSeek anymore
    m_stopWorker.store(true, std::memory_order_release);
    if (m_worker.joinable()) m_worker.join();
}

bool EngineSound::requestConfig(const sim::EngineParams& p, const sim::DrivetrainParams& t) {
    if (configPending()) return false;      // the audio thread has not read the last one
    const int spare = 1 - m_cfgIndex.load(std::memory_order_relaxed);
    m_cfgParams[spare] = p;
    m_cfgDrive[spare]  = t;
    m_cfgIndex.store(spare, std::memory_order_release);
    m_configGen.fetch_add(1, std::memory_order_release);
    return true;
}

void EngineSound::workerLoop() {
    while (!m_stopWorker.load(std::memory_order_acquire)) {
        const std::uint64_t w = m_writeFrame.load(std::memory_order_relaxed);
        const std::uint64_t r = m_readFrame.load(std::memory_order_acquire);
        if (w - r >= kLookaheadFrames) {
            // Already far enough ahead: give the device thread a moment
            // rather than spinning.
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            continue;
        }
        produceChunk();
    }
}

// Runs on the worker thread only: physics + synthesis for one chunk, written
// into the ring at the current write position. This is the thread that owns
// the engine and the synth state.
void EngineSound::produceChunk() {
    // Scaling this dt, rather than skipping engine.advance() calls or slowing
    // playback, is what makes this real slow motion: the synth still renders
    // one real audio sample per iteration below (so pitch and filter
    // response stay correct), but the engine underneath it turns through
    // less crank angle per sample - so both the crank on screen and the
    // firing rate feeding the exhaust note genuinely slow down together.
    const double dt = (1.0 / m_sampleRate) * static_cast<double>(m_timeScale.load(std::memory_order_relaxed));

    // A pending specification is applied here, on the thread that owns the
    // engine, at a chunk boundary - never mid-buffer.
    const unsigned gen = m_configGen.load(std::memory_order_acquire);
    if (gen != m_configAck.load(std::memory_order_relaxed)) {
        const int slot = m_cfgIndex.load(std::memory_order_acquire);
        m_engine.reconfigure(m_cfgParams[slot]);
        m_engine.drivetrain().setParams(m_cfgDrive[slot]);
        m_synth.init(m_cfgParams[slot], static_cast<float>(m_sampleRate));
        m_configAck.store(gen, std::memory_order_release);
    }

    m_engine.setThrottle(m_throttle.load(std::memory_order_relaxed));
    m_engine.setStarter(m_starterCmd.load(std::memory_order_relaxed));
    m_engine.setIgnition(m_ignitionCmd.load(std::memory_order_relaxed));
    m_engine.drivetrain().setBrake(m_brakeCmd.load(std::memory_order_relaxed));
    m_engine.drivetrain().setClutchPedal(m_clutchCmd.load(std::memory_order_relaxed));
    // The pedal has to be applied before the lever moves: whether the gearbox
    // will accept a change is decided by where the clutch is at that moment.
    const int gearReq = m_gearRequest.exchange(kNoGearRequest, std::memory_order_relaxed);
    if (gearReq != kNoGearRequest) m_engine.drivetrain().setGear(gearReq);
    const int shift = m_shiftDelta.exchange(0, std::memory_order_relaxed);
    if (shift != 0) {
        // From the gear a clutchless change is waiting for, if there is one:
        // otherwise a second tap during the wait would count up from neutral.
        const sim::Drivetrain& dt0 = m_engine.drivetrain();
        const int from = dt0.pendingGear() != 0 ? dt0.pendingGear() : dt0.gear();
        m_engine.drivetrain().setGear(from + shift);
    }

    const float gain = m_gain.load(std::memory_order_relaxed);
    std::size_t head = m_scopeHead.load(std::memory_order_relaxed);

    const std::uint64_t w = m_writeFrame.load(std::memory_order_relaxed);
    const std::size_t ringFrames = m_ring.size() / 2;
    const std::size_t base = static_cast<std::size_t>(w % ringFrames);

    for (std::size_t f = 0; f < kChunk; ++f) {
        m_engine.advance(dt);

        float left = 0.0f, right = 0.0f;
        m_synth.step(m_engine, gain, left, right);

        const std::size_t idx = (base + f) % ringFrames;
        m_ring[idx * 2 + 0] = static_cast<std::int16_t>(left  * 31000.0f);
        m_ring[idx * 2 + 1] = static_cast<std::int16_t>(right * 31000.0f);

        head = (head + 1) % kScope;
        m_scope[head].store(0.5f * (left + right), std::memory_order_relaxed);
    }

    m_scopeHead.store(head, std::memory_order_release);

    if (m_recording.load(std::memory_order_relaxed)) {
        // Ten minutes is about a hundred megabytes at 48 kHz; past that the
        // take simply stops growing rather than eating memory without limit.
        const std::uint64_t cap = static_cast<std::uint64_t>(m_sampleRate) * 600;
        std::lock_guard<std::mutex> lock(m_recMutex);
        if (m_recFrames.load(std::memory_order_relaxed) < cap) {
            for (std::size_t f = 0; f < kChunk; ++f) {
                const std::size_t idx = (base + f) % ringFrames;
                m_rec.push_back(m_ring[idx * 2 + 0]);
                m_rec.push_back(m_ring[idx * 2 + 1]);
            }
            m_recFrames.fetch_add(kChunk, std::memory_order_relaxed);
        }
    }

    const int spare = 1 - m_snapIndex.load(std::memory_order_relaxed);
    m_snap[spare] = m_engine.snapshot();
    m_snapIndex.store(spare, std::memory_order_release);

    // Publish last: everything above must be visible before a consumer can
    // see these frames as available.
    m_writeFrame.store(w + kChunk, std::memory_order_release);
}

// Runs on whatever thread the audio backend's real-time callback uses. Just
// a memcpy out of the ring the worker keeps filled - see the class comment.
bool EngineSound::onGetData(Chunk& chunk) {
    const std::uint64_t w = m_writeFrame.load(std::memory_order_acquire);
    const std::uint64_t r = m_readFrame.load(std::memory_order_relaxed);
    const std::uint64_t avail = w - r;
    const auto have = static_cast<std::size_t>(std::min<std::uint64_t>(avail, kChunk));

    const std::size_t ringFrames = m_ring.size() / 2;
    const std::size_t base = static_cast<std::size_t>(r % ringFrames);
    const std::size_t firstRun = std::min(have, ringFrames - base);

    std::memcpy(m_buffer.data(), m_ring.data() + base * 2,
               firstRun * 2 * sizeof(std::int16_t));
    if (firstRun < have) {
        std::memcpy(m_buffer.data() + firstRun * 2, m_ring.data(),
                   (have - firstRun) * 2 * sizeof(std::int16_t));
    }
    if (have < kChunk) {
        // The worker hasn't produced enough yet (startup warm-up, or it got
        // starved) - pad with silence rather than block the real-time
        // callback waiting for it.
        std::fill(m_buffer.begin() + static_cast<std::ptrdiff_t>(have * 2), m_buffer.end(),
                  std::int16_t{0});
    }

    m_readFrame.store(r + have, std::memory_order_release);

    chunk.samples     = m_buffer.data();
    chunk.sampleCount = m_buffer.size();
    return true;
}

sim::Snapshot EngineSound::snapshot() const {
    return m_snap[m_snapIndex.load(std::memory_order_acquire)];
}

void EngineSound::startRecording() {
    std::lock_guard<std::mutex> lock(m_recMutex);
    m_rec.clear();
    m_rec.reserve(static_cast<std::size_t>(m_sampleRate) * 2 * 60);
    m_recFrames.store(0, std::memory_order_relaxed);
    m_recording.store(true, std::memory_order_relaxed);
}

namespace {
void put16(std::ofstream& f, std::uint16_t v) {
    const char b[2] = {static_cast<char>(v & 0xFF), static_cast<char>(v >> 8)};
    f.write(b, 2);
}
void put32(std::ofstream& f, std::uint32_t v) {
    put16(f, static_cast<std::uint16_t>(v & 0xFFFF));
    put16(f, static_cast<std::uint16_t>(v >> 16));
}
} // namespace

std::string EngineSound::stopRecording(const std::string& dir, const std::string& stem) {
    m_recording.store(false, std::memory_order_relaxed);
    std::vector<std::int16_t> take;
    {
        std::lock_guard<std::mutex> lock(m_recMutex);
        take.swap(m_rec);
    }
    if (take.empty()) return {};

    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
    char stamp[32];
    const std::time_t now = std::time(nullptr);
    std::strftime(stamp, sizeof(stamp), "%Y%m%d-%H%M%S", std::localtime(&now));
    const std::string path = dir + "/" + stem + "-" + stamp + ".wav";

    std::ofstream f(path, std::ios::binary);
    if (!f) return {};
    const std::uint32_t dataBytes = static_cast<std::uint32_t>(take.size() * 2);
    f.write("RIFF", 4); put32(f, 36 + dataBytes); f.write("WAVE", 4);
    f.write("fmt ", 4); put32(f, 16);
    put16(f, 1);                         // PCM
    put16(f, 2);                         // stereo
    put32(f, m_sampleRate);
    put32(f, m_sampleRate * 4);          // byte rate
    put16(f, 4);                         // block align
    put16(f, 16);                        // bits per sample
    f.write("data", 4); put32(f, dataBytes);
    for (std::int16_t v : take) put16(f, static_cast<std::uint16_t>(v));
    return f ? path : std::string();
}

} // namespace audio
