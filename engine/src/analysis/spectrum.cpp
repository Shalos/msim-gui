#include "spectrum.h"

#include <cmath>
#include <numbers>

namespace mse
{
    namespace
    {
        constexpr uint32_t WindowCount = 5;
        constexpr uint32_t MaxTerms = 5;

        // Name and cosine-sum coefficients a0 ... a4 of each window, in the order of WindowType. Hann, Hamming and
        // Blackman are the classic ones; the flat top is the five-term window of the same name in common signal
        // processing libraries.
        struct WindowInfo
        {
            std::string_view Name;
            double Coefficients[MaxTerms];
        };

        constexpr WindowInfo Windows[WindowCount] = {
            {"rectangular", {1.0, 0.0, 0.0, 0.0, 0.0}},
            {"hann", {0.5, 0.5, 0.0, 0.0, 0.0}},
            {"hamming", {0.54, 0.46, 0.0, 0.0, 0.0}},
            {"blackman", {0.42, 0.5, 0.08, 0.0, 0.0}},
            {"flat_top", {0.21557895, 0.41663158, 0.277263158, 0.083578947, 0.006947368}},
        };

        bool isPowerOfTwo(uint64_t n)
        {
            return n != 0 && (n & (n - 1)) == 0;
        }

        // In-place radix-2 transform of a power-of-two length; `inverse` uses exp(+...) and does not scale.
        void transformPowerOfTwo(std::vector<std::complex<double>>& data, bool inverse)
        {
            const uint64_t n = data.size();
            //bit reversal
            for(uint64_t i = 1, j = 0; i < n; ++i)
            {
                uint64_t bit = n >> 1;
                for(; (j & bit) != 0; bit >>= 1)
                {
                    j ^= bit;
                }
                j ^= bit;
                if(i < j)
                {
                    std::swap(data[i], data[j]);
                }
            }
            for(uint64_t length = 2; length <= n; length <<= 1)
            {
                const double angle = (inverse ? 2.0 : -2.0) * std::numbers::pi / static_cast<double>(length);
                const uint64_t half = length / 2;
                for(uint64_t k = 0; k < half; ++k)
                {
                    //each twiddle factor from its own angle: no error accumulates along k
                    const std::complex<double> w(std::cos(angle * static_cast<double>(k)), std::sin(angle * static_cast<double>(k)));
                    for(uint64_t start = 0; start < n; start += length)
                    {
                        const std::complex<double> u = data[start + k];
                        const std::complex<double> v = data[start + k + half] * w;
                        data[start + k] = u + v;
                        data[start + k + half] = u - v;
                    }
                }
            }
        }
    }

    std::string_view getWindowName(WindowType window)
    {
        return Windows[static_cast<uint32_t>(window) % WindowCount].Name;
    }

    bool findWindow(std::string_view name, WindowType& window)
    {
        for(uint32_t i = 0; i < WindowCount; ++i)
        {
            if(Windows[i].Name == name)
            {
                window = static_cast<WindowType>(i);
                return true;
            }
        }
        return false;
    }

    double getCoherentGain(WindowType window)
    {
        return Windows[static_cast<uint32_t>(window) % WindowCount].Coefficients[0];
    }

    void makeWindow(WindowType window, uint32_t n, std::vector<double>& values)
    {
        const WindowInfo& info = Windows[static_cast<uint32_t>(window) % WindowCount];
        values.assign(n, info.Coefficients[0]);
        for(uint32_t term = 1; term < MaxTerms; ++term)
        {
            if(info.Coefficients[term] == 0.0)
            {
                continue;
            }
            const double sign = term % 2 == 1 ? -1.0 : 1.0;
            for(uint32_t i = 0; i < n; ++i)
            {
                //the angle reduced to one turn first, so that large i lose no accuracy
                const uint64_t turn = (static_cast<uint64_t>(i) * term) % n;
                values[i] += sign * info.Coefficients[term] * std::cos(2.0 * std::numbers::pi * static_cast<double>(turn) / static_cast<double>(n));
            }
        }
    }

    bool fourierTransform(std::vector<std::complex<double>>& data)
    {
        const uint64_t n = data.size();
        if(n == 0 || n > MaxSpectrumSamples)
        {
            return false;
        }
        if(isPowerOfTwo(n))
        {
            transformPowerOfTwo(data, false);
            return true;
        }
        //Bluestein: X[k] = conj(c[k]) * sum over i of (x[i] conj(c[i])) c[k - i] with the chirp c[i] = exp(j pi i^2 / n),
        //a convolution, computed with transforms of a power of two m >= 2n - 1
        uint64_t m = 1;
        while(m < 2 * n - 1)
        {
            m <<= 1;
        }
        std::vector<std::complex<double>> chirp(n);
        for(uint64_t i = 0; i < n; ++i)
        {
            //i^2 modulo 2n keeps the angle small: exp(j pi i^2 / n) has the period 2n in i^2
            const uint64_t square = (i * i) % (2 * n);
            const double angle = std::numbers::pi * static_cast<double>(square) / static_cast<double>(n);
            chirp[i] = std::complex<double>(std::cos(angle), std::sin(angle));
        }
        std::vector<std::complex<double>> a(m, std::complex<double>(0.0, 0.0));
        std::vector<std::complex<double>> b(m, std::complex<double>(0.0, 0.0));
        for(uint64_t i = 0; i < n; ++i)
        {
            a[i] = data[i] * std::conj(chirp[i]);
        }
        b[0] = chirp[0];
        for(uint64_t i = 1; i < n; ++i)
        {
            b[i] = chirp[i];
            b[m - i] = chirp[i];
        }
        transformPowerOfTwo(a, false);
        transformPowerOfTwo(b, false);
        for(uint64_t i = 0; i < m; ++i)
        {
            a[i] *= b[i];
        }
        transformPowerOfTwo(a, true);
        const double scale = 1.0 / static_cast<double>(m);
        for(uint64_t k = 0; k < n; ++k)
        {
            data[k] = a[k] * scale * std::conj(chirp[k]);
        }
        return true;
    }

    bool computeSpectrum(std::span<const double> samples, double samplePeriod, const SpectrumOptions& options, Spectrum& spectrum, std::string& error)
    {
        const uint64_t n = samples.size();
        if(n < 2)
        {
            error = "a spectrum needs at least 2 samples";
            return false;
        }
        if(n > MaxSpectrumSamples)
        {
            error = "a spectrum takes at most " + std::to_string(MaxSpectrumSamples) + " samples; the signal has " + std::to_string(n);
            return false;
        }
        if(!(samplePeriod > 0.0) || !std::isfinite(samplePeriod))
        {
            error = "the sample period must be positive";
            return false;
        }
        double mean = 0.0;
        for(double sample : samples)
        {
            if(!std::isfinite(sample))
            {
                error = "the signal has values that are not finite numbers";
                return false;
            }
            mean += sample;
        }
        mean /= static_cast<double>(n);

        std::vector<double> window;
        makeWindow(options.Window, static_cast<uint32_t>(n), window);
        double gain = 0.0;
        for(double value : window)
        {
            gain += value;
        }
        gain /= static_cast<double>(n);

        std::vector<std::complex<double>> data(n);
        for(uint64_t i = 0; i < n; ++i)
        {
            data[i] = std::complex<double>((samples[i] - (options.RemoveMean ? mean : 0.0)) * window[i], 0.0);
        }
        fourierTransform(data);

        const uint64_t bins = n / 2 + 1;
        spectrum.SampleCount = static_cast<uint32_t>(n);
        spectrum.CoherentGain = gain;
        spectrum.Resolution = 1.0 / (static_cast<double>(n) * samplePeriod);
        spectrum.Frequency.resize(bins);
        spectrum.Amplitude.resize(bins);
        spectrum.Phase.resize(bins);
        const double scale = 1.0 / (static_cast<double>(n) * gain);
        for(uint64_t k = 0; k < bins; ++k)
        {
            //every frequency but 0 and Nyquist appears twice in the two-sided transform: once here, once mirrored
            const bool single = k == 0 || (n % 2 == 0 && k == n / 2);
            spectrum.Frequency[k] = static_cast<double>(k) * spectrum.Resolution;
            spectrum.Amplitude[k] = (single ? 1.0 : 2.0) * std::abs(data[k]) * scale;
            spectrum.Phase[k] = std::arg(data[k]);
        }
        return true;
    }
}
