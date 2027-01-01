// Procedural mechanical effects for the 11-second Last Stand sequence.
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <fstream>
#include <iostream>
#include <numbers>
#include <random>
#include <unsupported/Eigen/FFT>
#include <vector>

namespace {
using namespace std;
constexpr int rate = 48000;
constexpr double tau = 2 * numbers::pi;
using Stereo = array<double, 2>;
using Signal = vector<double>;
size_t samples(double seconds) {
    return lround(rate * seconds);
}
double clamp01(double x) {
    return clamp(x, 0., 1.);
}

// A brush motor with eccentric rotor and commutator chatter.
struct Motor {
    double phase = 0;
    double operator()(double hz, double t) {
        phase += hz * (1 + .018 * sin(97 * t)) * tau / rate;
        double brush = sin(phase * 4.02 + 1.35 * sin(phase * 1.02));
        return tanh(1.6 * sin(phase) + .66 * brush + .32 * sin(phase * 2.01));
    }
};

struct Mixer {
    mt19937 rng{223};
    vector<Stereo> mix = vector<Stereo>(11 * rate);
    template <class F> void add(double start, double length, double pan, F signal) {
        auto base = samples(start), n = samples(length);
        double l = sqrt(1 - pan), r = sqrt(1 + pan);
        for (size_t i = 0; i < n && i + base < mix.size(); i++) {
            double x = signal(i, double(i) / rate);
            mix[i + base][0] += x * l;
            mix[i + base][1] += x * r;
        }
    }

    // Pad only short randomly timed bursts to avoid large prime FFT sizes.
    Signal band(double length, double low, double high) {
        size_t count = samples(length), n = length < .11 ? bit_ceil(count) : count;
        Signal noise(n);
        normal_distribution<double> normal;
        for (auto &x : noise)
            x = normal(rng);
        Eigen::FFT<double> fft;
        vector<complex<double>> spectrum;
        fft.fwd(spectrum, noise);
        for (size_t i = 0; i < n; ++i) {
            double freq = double(min(i, n - i)) * rate / n;
            spectrum[i] *= pow(min(1., freq / low), 2) / (1 + pow(freq / high, 6));
        }
        fft.inv(noise, spectrum);
        noise.resize(count);
        double sum = 0, squares = 0;
        for (double x : noise) {
            sum += x;
            squares += x * x;
        }
        double sigma = sqrt(max(0., squares / count - pow(sum / count, 2))) + 1e-9;
        for (double &x : noise)
            x /= sigma;
        return noise;
    }
    void burst(double start, double gain, double low, double high, double decay, double pan = 0) {
        auto x = band(6 * decay, low, high);
        add(start, 6 * decay, pan,
            [&](size_t i, double t) { return gain * x[i] * exp(-t / decay) * min(1., 900 * t); });
    }
    void servo(double start, double duration, double gain, double pan) {
        auto x = band(duration, 460, 1810);
        Motor motor;
        add(start, duration, pan, [&](size_t i, double t) {
            double run = min(1., t * 18) * min(1., (duration - t) * 12);
            double hz = 103 + 131 * sin(numbers::pi * t / duration) + 42 * run;
            return gain * run * (.59 * motor(hz, t) + .66 * x[i]);
        });
        burst(start + duration - .035, gain * 1.4, 880, 3810, .035, pan);
    }
    void impact(double start, double force, double pan) {
        // The sole hits first, then the stop and the ringing metal case.
        add(start, 1, pan, [=](size_t, double t) {
            return .48 * force * sin(tau * (43 * t + 2.6 * (1 - exp(-36 * t)))) * exp(-10 * t);
        });
        burst(start, force * .29, 38, 142, .132, pan);
        burst(start, force * .14, 540, 4100, .035, pan);
        burst(start + .066, force * .15, 260, 1340, .056, pan);
        for (auto [hz, decay] : array<pair<int, int>, 4>{{{216, 12}, {536, 17}, {871, 21}, {1936, 27}}})
            add(start + .066, 1, pan,
                [=](size_t, double t) { return .068 * force * sin(tau * hz * t) * exp(-decay * t); });
    }
    void synthesize() {
        for (int side : {-1, 1}) {
            auto bass = band(11, 32, 126), air = band(11, 300, 1200);
            add(0, 11, .8 * side, [&](size_t i, double) { return .029 * bass[i] + .008 * air[i]; });
        }
        constexpr array contacts{1.03, 1.79, 2.617, 3.542, 4.433, 4.683, 6.16, 6.88};
        for (size_t i = 0; i < contacts.size(); i++) {
            double pan = i % 2 ? .26 : -.26;
            servo(contacts[i] - .49, .48, .047, pan);
            impact(contacts[i], i == 1 || i == 5 ? .44 : .85, pan);
        }
        // Incoming fire, collar rupture and helmet ejection.
        Motor incoming, helmet, charge;
        add(1.59, .21, -.6,
            [&](size_t, double t) { return .2 * pow(t / .21, 2) * incoming(1870 - 6200 * t, t); });
        burst(1.8, .77, 230, 6400, .057);
        burst(1.8, .59, 42, 170, .29);
        burst(1.81, .22, 450, 2600, .22, .41);
        add(1.83, 1, .58,
            [&](size_t, double t) { return .16 * helmet(146 + 760 * exp(-7 * t), t) * exp(-4 * t); });
        impact(4.36, .49, .84);
        for (int i = 0; i < 76; i++) {
            double start = 1.83 + exponential_distribution<double>(1 / 2.3)(rng);
            if (start < 7.85) {
                double gain = uniform_real_distribution<double>(.02, .09)(rng);
                burst(start, gain, 2100, 7100, uniform_real_distribution<double>(.003, .018)(rng), .24);
            }
        }
        // Lift, latch, then briefly duck the hangar bed before discharge.
        servo(5.62, .94, .073, -.42);
        impact(6.56, .21, -.4);
        servo(6.92, 1.15, .094, -.42);
        impact(8.07, .33, -.32);
        add(7.62, .64, -.22,
            [&](size_t, double t) { return .105 * pow(t / .64, 2) * charge(224 + 2380 * t * t, t); });
        for (size_t i = 0; i < mix.size(); i++)
            for (double &ch : mix[i])
                ch *= 1 - .96 * clamp01((double(i) / rate - 8.18) / .09);

        Motor rotor, sideband;
        auto arc = band(1.61, 560, 3440);
        add(8.4, 1.61, -.18, [&](size_t i, double t) {
            double hz = 124 + 1240 * exp(-4.55 * t) + 620 * exp(-48 * t);
            double whip = rotor(hz, t) + .59 * sideband(hz * (1.03 + .92 * exp(-8 * t)), t);
            double plasma = arc[i] * (.64 + .36 * sin(tau * (61 * t + 4 * exp(-10 * t))));
            return min(1., t * 700) * clamp01((1.56 - t) * 4) *
                   ((.38 * exp(-3.1 * t) + .052) * whip + .105 * plasma);
        });
        burst(8.4, .47, 400, 5500, .071, -.22);
        burst(8.41, .64, 30, 145, .39);
        burst(8.63, .18, 82, 484, .49, .29);
        burst(9.84, .14, 117, 724, .2);

        // Each cross-channel return loses treble and feeds the next reflection.
        auto echo = mix;
        for (auto [delay, gain] :
             array<pair<double, double>, 4>{{{.086, .25}, {.101, .57}, {.119, .55}, {.152, .48}}}) {
            size_t offset = samples(delay);
            for (size_t i = echo.size(); i-- > 0;)
                for (int c : {0, 1}) {
                    double x = 0;
                    if (i >= offset) {
                        auto j = i - offset;
                        x = gain * .5 * (echo[j][1 - c] + echo[j ? j - 1 : 0][1 - c]);
                    }
                    echo[i][c] = x;
                    mix[i][c] += x;
                }
        }
    }
    void save(const char *path) const {
        ofstream out(path, ios::binary);
        out.exceptions(ios::badbit | ios::failbit);
        auto le = [&](uint32_t x, int n = 4) {
            for (int i = 0; i < n; i++)
                out.put(static_cast<char>(x >> (8 * i)));
        };
        out << "RIFF";
        le(36 + 4 * mix.size());
        out << "WAVEfmt ";
        le(16);
        le(1, 2);
        le(2, 2);
        le(rate);
        le(4 * rate);
        le(4, 2);
        le(16, 2);
        out << "data";
        le(4 * mix.size());
        for (size_t i = 0; i < mix.size(); i++) {
            double t = double(i) / rate, fade = clamp01(min(t * 5, (11 - t) * 2.4));
            for (double x : mix[i])
                le(static_cast<int16_t>(tanh(x * fade * 1.54) * 17500), 2);
        }
        out.close();
    }
};
} // namespace
int main(int argc, char **argv) try {
    if (argc != 2)
        throw std::runtime_error("Usage: stand_foley effects.wav");
    Mixer mixer;
    mixer.synthesize();
    mixer.save(argv[1]);
    return 0;
} catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
}
