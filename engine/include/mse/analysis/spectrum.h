#pragma once

#include <complex>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

// Frequency analysis of a sampled signal: the discrete Fourier transform, window functions, and the single-sided
// amplitude and phase spectrum.
namespace mse
{
    enum class WindowType : uint8_t
    {
        RECTANGULAR,
        HANN,
        HAMMING,
        BLACKMAN,
        FLAT_TOP
    };

    // "rectangular", "hann", "hamming", "blackman", "flat_top"
    std::string_view getWindowName(WindowType window);
    // Returns false if the name is none of them.
    bool findWindow(std::string_view name, WindowType& window);

    // The window's coherent gain: the mean of its values, by which a windowed spectrum is divided so that a sine
    // keeps its amplitude. Rectangular 1, Hann 0.5, Hamming 0.54, Blackman 0.42, flat top 0.21557895.
    double getCoherentGain(WindowType window);

    // The n values of a window in its periodic form, w[i] = a0 - a1 cos(2 pi i / n) + a2 cos(4 pi i / n) - ..., the
    // form for spectral analysis: its mean is a0 exactly (up to rounding), and a sine with a whole number of periods
    // in the n samples keeps its phase. Coefficients: Hann 0.5, 0.5; Hamming 0.54, 0.46; Blackman 0.42, 0.5, 0.08;
    // flat top 0.21557895, 0.41663158, 0.277263158, 0.083578947, 0.006947368.
    void makeWindow(WindowType window, uint32_t n, std::vector<double>& values);

    // Most samples a transform takes (2^20). A longer signal is analysed in a part or thinned out by the caller.
    inline constexpr uint32_t MaxSpectrumSamples = 1048576;

    // The discrete Fourier transform X[k] = sum over i of x[i] exp(-2 pi j i k / n), in place, for any n up to
    // MaxSpectrumSamples: radix 2 for a power of two, Bluestein's algorithm (three transforms of a power of two)
    // otherwise. Returns false and leaves the data alone if n is 0 or too large.
    bool fourierTransform(std::vector<std::complex<double>>& data);

    struct SpectrumOptions
    {
        WindowType Window = WindowType::RECTANGULAR;
        // Subtract the mean of the samples before the window is applied (the bin at frequency 0 is then 0).
        bool RemoveMean = false;
    };

    // The single-sided spectrum of n real samples taken every `samplePeriod` seconds: floor(n / 2) + 1 bins.
    //   Frequency[k] = k / (n * samplePeriod)
    //   Amplitude[k] = |X[k]| / (n * g) for k = 0 and, if n is even, for the last bin (the Nyquist frequency);
    //                  2 |X[k]| / (n * g) for every other bin, g the window's coherent gain. A sine of amplitude A
    //                  with a whole number of periods in the samples appears with amplitude A in its bin, for every
    //                  window; a constant c appears as |c| in bin 0.
    //   Phase[k]     = the argument of X[k] in radians, -pi to pi: a signal A cos(2 pi f t + p) has the phase p in
    //                  its bin (a sine has -pi / 2).
    struct Spectrum
    {
        std::vector<double> Frequency;
        std::vector<double> Amplitude;
        std::vector<double> Phase;
        // Distance of two bins: 1 / (n * samplePeriod).
        double Resolution = 0.0;
        // The mean of the window's values that the amplitudes were divided by.
        double CoherentGain = 1.0;
        uint32_t SampleCount = 0;
    };

    // Returns false and sets `error` if there are fewer than 2 or more than MaxSpectrumSamples samples, the sample
    // period is not positive and finite, or a sample is not finite.
    bool computeSpectrum(std::span<const double> samples, double samplePeriod, const SpectrumOptions& options, Spectrum& spectrum, std::string& error);
}
