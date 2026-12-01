// PC comparison of packet counts and actual timing error: A, A2, B/C and D.
// With a folder name, it also writes each job's step times there for other tools.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "motion.hpp"

int main(int argc, char** argv) {  // [dump folder] [file of "dx dy speed" lines]
    std::vector<std::pair<std::string, std::vector<Move>>> jobs;
    for (float n : {80.f, 40.f, 16.f, 8.f, 1.f}) jobs.push_back({"lines" + std::to_string(int(n)), {{n, 0, 16000}}});
    for (auto [name, radius, segment, speed] : {std::tuple{"circle10", 800.0, 16.0, 8000.f}, {"circle2", 160.0, 8.0, 4000.f}}) {
        std::vector<Move> m;
        const int n = int(std::lround(2 * M_PI * radius / segment));
        for (int i = 0; i < n; ++i) {
            const double a = 2 * M_PI * i / n, b = 2 * M_PI * (i + 1) / n;
            m.push_back({float(radius * (cos(b) - cos(a))), float(radius * (sin(b) - sin(a))), speed});
        }
        jobs.push_back({name, m});
    }
    jobs.push_back({"reversals", {{80, 0, 16000}, {-80, 0, 16000}}});
    if (argc > 2) {
        std::ifstream in(argv[2]);
        std::vector<Move> m;
        Move v;
        while (in >> v.dx >> v.dy >> v.speed) m.push_back(v);
        if (!m.empty()) jobs.push_back({"gcode", m});
    }
    auto source = std::make_unique<MotionSource>();
    auto packer = std::make_unique<Packer>();
    printf("%-10s %3s %8s | packets (steps each), worst error us early/late\n", "job", "tol", "steps");
    bool failed = false;
    for (auto& [name, moves] : jobs) {
        const uint32_t total = std::max<uint32_t>(moves.size(), 3000);
        for (double us : {2.0, 10.0, 25.0}) {
            MotionConfig c;
            c.tolerance = us * 150;
            std::vector<double> ideal;
            std::vector<int> dirs;
            source->begin(moves.data(), moves.size(), total, c);
            Span s;
            while (source->next(s)) for (uint32_t i = 0; i < s.count; ++i) { ideal.push_back(s.time(i)); dirs.push_back(s.dir); }
            if (argc > 1 && us == 2.0) {
                std::ofstream f(std::string(argv[1]) + "/" + name + ".txt");
                for (size_t i = 0; i < ideal.size(); ++i) f << (unsigned long long)ideal[i] << ' ' << dirs[i] << '\n';
            }
            printf("%-10s %3.0f %8zu |", name.c_str(), us, ideal.size());
            for (int which = 0; which < 4; ++which) {
                const char* label[] = {"A", "A2", "B/C", "D"};
                const double overhead = which < 2 ? 4 : 0;
                packer->begin(moves.data(), moves.size(), total, c, uint32_t(overhead));
                size_t k = 0, packets = 0;
                double last = 0, early = 0, late = 0;
                for (;;) {
                    LinearPacket l{};
                    QuadPacket q{};
                    IntPacket d{};
                    const bool more = which == 0 ? packer->next_linear(l) : which == 1 ? packer->next_merged(l)
                                    : which == 2 ? packer->next_quad(q) : packer->next_int(d);
                    if (!more) break;
                    ++packets;
                    const uint32_t n = which < 2 ? l.count : which == 2 ? q.count : d.count;
                    const int dir = which < 2 ? l.dir : which == 2 ? q.dir : d.dir ? 1 : -1;
                    const double start = last;
                    double gap = d.interval;
                    for (uint32_t i = 0; i < n; ++i, ++k) {
                        if (k >= ideal.size()) { printf(" TOO MANY STEPS\n"); return 1; }
                        double t;
                        if (which < 2) t = start + overhead + double(l.period) * (i + 1);
                        else if (which == 2) t = q.t0 + q.gap * i + q.add * i * (i - 1.0) / 2;
                        else { t = last + gap; gap += d.add; }
                        const double e = (t - ideal[k]) / 150;
                        early = std::min(early, e);
                        late = std::max(late, e);
                        if (dir != dirs[k] || (k && t - last < c.min_gap - 1)) failed = true;
                        last = t;
                    }
                    if (std::fabs(last - packer->last_time()) > 1) failed = true;
                }
                // Checked at sample points, so A and B/C may go slightly over. D may not.
                const double allowed = which == 3 ? us + 0.02 : us * 1.25 + 0.02;
                const bool bad = k != ideal.size() || early < -allowed || late > (which == 3 ? 0.02 : allowed);
                if (bad && !packer->clamped()) failed = true;
                printf("  %s %zu (%.0f) %.2f/%.2f%s", label[which], packets, double(k) / packets, early, late, bad ? " BAD" : "");
            }
            printf("\n");
        }
    }
    printf(failed ? "FAILED\n" : "comparison checks passed\n");
    return failed;
}
