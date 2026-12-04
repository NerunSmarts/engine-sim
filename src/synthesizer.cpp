#include "../include/synthesizer.h"

#include "../include/utilities.h"
#include "../include/delta.h"

#include <algorithm>
#include <cassert>
#include <cmath>

#undef min
#undef max

Synthesizer::Synthesizer() {
    m_inputChannels = nullptr;
    m_inputChannelCount = 0;
    m_inputBufferSize = 0;
    m_inputWriteOffset = 0.0;
    m_inputSamplesRead = 0;

    m_audioBufferSize = 0;

    m_inputSampleRate = 0.0;
    m_audioSampleRate = 0.0;

    m_lastInputSampleOffset = 0.0;

    m_run = true;
    m_thread = nullptr;
    m_filters = nullptr;
}

Synthesizer::~Synthesizer() {
    assert(m_inputChannels == nullptr);
    assert(m_thread == nullptr);
    assert(m_filters == nullptr);
}

void Synthesizer::initialize(const Parameters &p) {
    m_inputChannelCount = p.inputChannelCount;
    m_inputBufferSize = p.inputBufferSize;
    m_inputWriteOffset = p.inputBufferSize;
    m_audioBufferSize = p.audioBufferSize;
    m_inputSampleRate = p.inputSampleRate;
    m_audioSampleRate = p.audioSampleRate;
    m_audioParameters = p.initialAudioParameters;

    m_inputSamplesRead = 0;

    m_inputWriteOffset = 0;
    m_processed = true;

    m_audioBuffer.initialize(p.audioBufferSize);
    m_inputChannels = new InputChannel[p.inputChannelCount];
    for (int i = 0; i < p.inputChannelCount; ++i) {
        m_inputChannels[i].transferBuffer = new float[p.inputBufferSize];
        m_inputChannels[i].data.initialize(p.inputBufferSize);
    }

    m_filters = new ProcessingFilters[p.inputChannelCount];
    for (int i = 0; i < p.inputChannelCount; ++i) {
        m_filters[i].airNoiseLowPass.setCutoffFrequency(
            m_audioParameters.airNoiseFrequencyCutoff, m_audioSampleRate);

        m_filters[i].derivative.m_dt = 1 / m_audioSampleRate;

        m_filters[i].inputDcFilter.setCutoffFrequency(10.0);
        m_filters[i].inputDcFilter.m_dt = 1 / m_audioSampleRate;

        m_filters[i].jitterFilter.initialize(
            10,
            m_audioParameters.inputSampleNoiseFrequencyCutoff,
            m_audioSampleRate);

        m_filters[i].antialiasing.setCutoffFrequency(1900.0f, m_audioSampleRate);
    }

    m_levelingFilter.p_target = m_audioParameters.levelerTarget;
    m_levelingFilter.p_maxLevel = m_audioParameters.levelerMaxGain;
    m_levelingFilter.p_minLevel = m_audioParameters.levelerMinGain;
    m_antialiasing.setCutoffFrequency(m_audioSampleRate * 0.45f, m_audioSampleRate);

    for (int i = 0; i < m_audioBufferSize; ++i) {
        m_audioBuffer.write(0);
    }

    m_fiTargetState = {};
    m_fiCurrentState = {};
    m_scPhase = 0.0;
    m_turboPhase = 0.0;
    m_bovModPhase = 0.0;
    m_fiBandLow = 0.0f;
    m_fiBandHigh = 0.0f;
}

void Synthesizer::initializeImpulseResponse(
    const int16_t *impulseResponse,
    unsigned int samples,
    float volume,
    int index)
{
    unsigned int clippedLength = 0;
    for (unsigned int i = 0; i < samples; ++i) {
        if (std::abs(impulseResponse[i]) > 100) {
            clippedLength = i + 1;
        }
    }

    const unsigned int sampleCount = std::min(10000U, clippedLength);
    m_filters[index].convolution.initialize(sampleCount);
    for (unsigned int i = 0; i < sampleCount; ++i) {
        m_filters[index].convolution.getImpulseResponse()[i] =
            volume * impulseResponse[i] / INT16_MAX;
    }
}

void Synthesizer::startAudioRenderingThread() {
    m_run = true;
    m_thread = new std::thread(&Synthesizer::audioRenderingThread, this);
}

void Synthesizer::endAudioRenderingThread() {
    if (m_thread != nullptr) {
        m_run = false;
        endInputBlock();

        m_thread->join();
        delete m_thread;

        m_thread = nullptr;
    }
}

void Synthesizer::destroy() {
    m_audioBuffer.destroy();

    for (int i = 0; i < m_inputChannelCount; ++i) {
        m_inputChannels[i].data.destroy();
        m_filters[i].convolution.destroy();
    }

    delete[] m_inputChannels;
    delete[] m_filters;

    m_inputChannels = nullptr;
    m_filters = nullptr;

    m_inputChannelCount = 0;
}

int Synthesizer::readAudioOutput(int samples, int16_t *buffer) {
    std::lock_guard<std::mutex> lock(m_lock0);

    const int newDataLength = m_audioBuffer.size();
    if (newDataLength >= samples) {
        m_audioBuffer.readAndRemove(samples, buffer);
    }
    else {
        m_audioBuffer.readAndRemove(newDataLength, buffer);
        memset(
            buffer + newDataLength,
            0,
            sizeof(int16_t) * ((size_t)samples - newDataLength));
    }
    
    const int samplesConsumed = std::min(samples, newDataLength);

    return samplesConsumed;
}

void Synthesizer::waitProcessed() {
    {
        std::unique_lock<std::mutex> lk(m_lock0);
        m_cv0.wait(lk, [this] { return m_processed; });
    }
}

void Synthesizer::writeInput(const double *data) {
    m_inputWriteOffset += (double)m_audioSampleRate / m_inputSampleRate;
    if (m_inputWriteOffset >= (double)m_inputBufferSize) {
        m_inputWriteOffset -= (double)m_inputBufferSize;
    }

    for (int i = 0; i < m_inputChannelCount; ++i) {
        RingBuffer<float> &buffer = m_inputChannels[i].data;
        const double lastInputSample = m_inputChannels[i].lastInputSample;
        const size_t baseIndex = buffer.writeIndex();
        const double distance =
            inputDistance(m_inputWriteOffset, m_lastInputSampleOffset);
        double s =
            inputDistance(baseIndex, m_lastInputSampleOffset);
        for (; s <= distance; s += 1.0) {
            if (s >= m_inputBufferSize) s -= m_inputBufferSize;

            const double f = s / distance;
            const double sample = lastInputSample * (1 - f) + data[i] * f;

            buffer.write(m_filters[i].antialiasing.fast_f(static_cast<float>(sample)));
        }

        m_inputChannels[i].lastInputSample = data[i];
    }

    m_lastInputSampleOffset = m_inputWriteOffset;
}

void Synthesizer::setForcedInductionState(const ForcedInductionState &state) {
    m_fiTargetState = state;
}

float Synthesizer::renderForcedInductionAudio(float levelingTarget) {
    const float vol = m_audioParameters.forcedInductionVolume;
    if (vol <= 0.0001f || m_audioSampleRate <= 0.0f) {
        return 0.0f;
    }

    const ForcedInductionState target = m_fiTargetState;
    constexpr float smooth = 0.006f;
    const float scAmpSmooth = (target.superchargerAmplitude > m_fiCurrentState.superchargerAmplitude) ? 0.012f : 0.004f;
    const float bovSmooth = (target.bovAmplitude > m_fiCurrentState.bovAmplitude) ? 0.015f : 0.0018f;
    m_fiCurrentState.superchargerFreq += (target.superchargerFreq - m_fiCurrentState.superchargerFreq) * smooth;
    m_fiCurrentState.superchargerAmplitude += (target.superchargerAmplitude - m_fiCurrentState.superchargerAmplitude) * scAmpSmooth;
    m_fiCurrentState.turboFreq += (target.turboFreq - m_fiCurrentState.turboFreq) * smooth;
    m_fiCurrentState.turboAmplitude += (target.turboAmplitude - m_fiCurrentState.turboAmplitude) * smooth;
    m_fiCurrentState.bovAmplitude += (target.bovAmplitude - m_fiCurrentState.bovAmplitude) * bovSmooth;
    m_fiCurrentState.airRushAmplitude += (target.airRushAmplitude - m_fiCurrentState.airRushAmplitude) * smooth;

    const float totalActive =
        m_fiCurrentState.superchargerAmplitude
        + m_fiCurrentState.turboAmplitude
        + m_fiCurrentState.bovAmplitude
        + m_fiCurrentState.airRushAmplitude;
    if (totalActive <= 1e-5f) {
        return 0.0f;
    }

    // Fast white noise (-1..1)
    uint32_t x = m_fiRngState;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    m_fiRngState = x;
    const float whiteNoise = static_cast<float>(static_cast<int32_t>(x)) * (1.0f / 2147483648.0f);

    // Band-limited hiss / pressurized air release shaping
    m_fiBandHigh += (whiteNoise - m_fiBandHigh) * 0.35f;
    const float hpNoise = whiteNoise - m_fiBandHigh;
    m_fiBandLow += (hpNoise - m_fiBandLow) * 0.45f;
    const float bpNoise = m_fiBandLow;

    const double invSr = 1.0 / static_cast<double>(m_audioSampleRate);
    const double twoPi = 2.0 * constants::pi;

    float sample = 0.0f;

    // Twin-screw / roots / centrifugal supercharger gear + lobe whine
    if (m_fiCurrentState.superchargerAmplitude > 1e-4f) {
        // superchargerFreq is already the lobe-pulse frequency (in Hz)
        const double scFreq = std::clamp(static_cast<double>(m_fiCurrentState.superchargerFreq), 60.0, 4500.0);
        m_scPhase = std::fmod(m_scPhase + twoPi * scFreq * invSr, twoPi);

        // Nyquist guard: smoothly attenuate upper harmonics before they exceed 18 kHz
        const double nyquistLimit = m_audioSampleRate * 0.42;
        const float h6Fade = (scFreq * 6.0 < nyquistLimit) ? 1.0f : 0.0f;
        const float h8Fade = (scFreq * 8.0 < nyquistLimit) ? 1.0f : 0.0f;

        // 1. Rotor lobe fundamental + 2nd/3rd lobe harmonics (warm mechanical body)
        const float lobeTone =
            0.55f * static_cast<float>(std::sin(m_scPhase)) +
            0.30f * static_cast<float>(std::sin(2.0 * m_scPhase)) +
            0.15f * static_cast<float>(std::sin(3.0 * m_scPhase));

        // 2. High-order gear mesh whine (6x and 8x lobe freq -> ~1.5 kHz to 7 kHz scream)
        const float gearWhine =
            0.65f * h6Fade * static_cast<float>(std::sin(6.0 * m_scPhase)) +
            0.35f * h8Fade * static_cast<float>(std::sin(8.0 * m_scPhase));

        // 3. Nonlinear throttle/boost curve: subtle at cruise, piercing under hard boost
        const float amp = m_fiCurrentState.superchargerAmplitude;
        const float loadCurve = std::clamp(amp * amp * 1.35f, 0.0f, 1.2f);
        const float highGain = std::clamp(m_audioParameters.superchargerHighFreqVolume, 0.0f, 1.0f) * loadCurve;

        sample += amp * (0.45f * lobeTone + highGain * gearWhine + 0.16f * bpNoise);
    }

    // Turbocharger compressor blade whistle & turbine airflow rush
    // Scaled relative to blower whine so default FI=70 sits comfortably behind exhaust
    if (m_fiCurrentState.turboAmplitude > 1e-4f) {
        const double turboFreq = std::clamp(static_cast<double>(m_fiCurrentState.turboFreq), 180.0, 9000.0);
        m_turboPhase = std::fmod(m_turboPhase + twoPi * turboFreq * invSr, twoPi);
        const float whistle =
            0.68f * static_cast<float>(std::sin(m_turboPhase))
            + 0.22f * static_cast<float>(std::sin(2.0 * m_turboPhase));
        sample += 0.20f * m_fiCurrentState.turboAmplitude * (0.65f * whistle + 0.45f * bpNoise);
    }

    // BOV pressurized air release & flutter on throttle lift + bypass rush
    if (m_fiCurrentState.bovAmplitude > 1e-4f || m_fiCurrentState.airRushAmplitude > 1e-4f) {
        m_bovModPhase = std::fmod(m_bovModPhase + twoPi * 26.0 * invSr, twoPi);
        const float flutter = 0.80f + 0.25f * static_cast<float>(std::sin(m_bovModPhase));
        sample += 0.58f * m_fiCurrentState.bovAmplitude * flutter * (1.25f * bpNoise);
        sample += 0.25f * m_fiCurrentState.airRushAmplitude * (0.45f * bpNoise);
    }

    return sample * (levelingTarget * 0.28f) * vol;
}

void Synthesizer::endInputBlock() {
    std::unique_lock<std::mutex> lk(m_inputLock); 

    for (int i = 0; i < m_inputChannelCount; ++i) {
        m_inputChannels[i].data.removeBeginning(m_inputSamplesRead);
    }

    if (m_inputChannelCount != 0) {
        m_latency = m_inputChannels[0].data.size();
    }
    
    m_inputSamplesRead = 0;
    m_processed = false;

    lk.unlock();
    m_cv0.notify_one();
}

void Synthesizer::audioRenderingThread() {
    while (m_run) {
        renderAudio();
    }
}

#undef max
void Synthesizer::renderAudio() {
    std::unique_lock<std::mutex> lk0(m_lock0);

    m_cv0.wait(lk0, [this] {
        const bool inputAvailable =
            m_inputChannels[0].data.size() > 0
            && m_audioBuffer.size() < 2000;
        return !m_run || (inputAvailable && !m_processed);
    });

    const int n = std::min(
        std::max(0, 2000 - (int)m_audioBuffer.size()),
        (int)m_inputChannels[0].data.size());

    for (int i = 0; i < m_inputChannelCount; ++i) {
        m_inputChannels[i].data.read(n, m_inputChannels[i].transferBuffer);
    }
    
    m_inputSamplesRead = n;
    m_processed = true;

    lk0.unlock();

    for (int i = 0; i < m_inputChannelCount; ++i) {
        m_filters[i].airNoiseLowPass.setCutoffFrequency(
            static_cast<float>(m_audioParameters.airNoiseFrequencyCutoff), m_audioSampleRate);
        m_filters[i].jitterFilter.setJitterScale(m_audioParameters.inputSampleNoise);
    }

    for (int i = 0; i < n; ++i) {
        m_audioBuffer.write(renderAudio(i));
    }

    m_cv0.notify_one();
}

double Synthesizer::getLatency() const {
    return (double)m_latency / m_audioSampleRate;
}

int Synthesizer::inputDelta(int s1, int s0) const {
    return (s1 < s0)
        ? m_inputBufferSize - s0 + s1
        : s1 - s0;
}

double Synthesizer::inputDistance(double s1, double s0) const {
    return (s1 < s0)
        ? (double)m_inputBufferSize - s0 + s1
        : s1 - s0;
}

void Synthesizer::setInputSampleRate(double sampleRate) {
    if (sampleRate != m_inputSampleRate) {
        std::lock_guard<std::mutex> lock(m_lock0);
        m_inputSampleRate = sampleRate;
    }
}

int16_t Synthesizer::renderAudio(int inputSample) {
    const float airNoise = m_audioParameters.airNoise;
    const float dF_F_mix = m_audioParameters.dF_F_mix;
    const float convAmount = m_audioParameters.convolution;

    float signal = 0;
    for (int i = 0; i < m_inputChannelCount; ++i) {
        const float jitteredSample =
            m_filters[i].jitterFilter.fast_f(m_inputChannels[i].transferBuffer[inputSample]);

        const float f_in = jitteredSample;
        const float f_dc = m_filters[i].inputDcFilter.fast_f(f_in);
        const float f = f_in - f_dc;
        const float f_p = m_filters[i].derivative.f(f_in);

        uint32_t rng = m_audioRngState;
        rng ^= rng << 13;
        rng ^= rng >> 17;
        rng ^= rng << 5;
        m_audioRngState = rng;
        const float noise = static_cast<float>(static_cast<int32_t>(rng)) * (1.0f / 2147483648.0f);
        const float r =
            m_filters->airNoiseLowPass.fast_f(noise);
        const float r_mixed =
            airNoise * r + (1 - airNoise);

        float v_in =
            f_p * dF_F_mix
            + f * r_mixed * (1 - dF_F_mix);
        if (std::fpclassify(v_in) == FP_SUBNORMAL) {
            v_in = 0;
        }

        const float v =
            convAmount * m_filters[i].convolution.f(v_in)
            + (1 - convAmount) * v_in;

        signal += v;
    }

    signal = m_antialiasing.fast_f(signal);

    m_levelingFilter.p_target = m_audioParameters.levelerTarget;
    const float fiAudio = renderForcedInductionAudio(m_audioParameters.levelerTarget);
    const float v_leveled = (m_levelingFilter.f(signal) + fiAudio) * m_audioParameters.volume;
    int r_int = std::lround(v_leveled);
    if (r_int > INT16_MAX) {
        r_int = INT16_MAX;
    }
    else if (r_int < INT16_MIN) {
        r_int = INT16_MIN;
    }

    return static_cast<int16_t>(r_int);
}

double Synthesizer::getLevelerGain() {
    std::lock_guard<std::mutex> lock(m_lock0);
    return m_levelingFilter.getAttenuation();
}

Synthesizer::AudioParameters Synthesizer::getAudioParameters() {
    std::lock_guard<std::mutex> lock(m_lock0);
    return m_audioParameters;
}

void Synthesizer::setAudioParameters(const AudioParameters &params) {
    std::lock_guard<std::mutex> lock(m_lock0);
    m_audioParameters = params;
}
