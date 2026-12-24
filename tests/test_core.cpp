/* Host test of the core: test_core <directory of the DCS records and files> */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include <fstream>
#include <sstream>
#include <string>

#include "bcmCore.h"
#include "bcmSim.h"
#include "ntpClock.h"

using namespace bcm;

static int failures = 0;
static void check(const char *what, bool ok)
{
    printf("%s %s\n", ok ? "ok  " : "FAIL", what);
    failures += !ok;
}

static std::string slurp(const std::string &path)
{
    std::ifstream f(path.c_str());
    std::stringstream s;
    s << f.rdbuf();
    return s.str();
}

/* The cycle measured on dante064 (word, calibration strobe after 0.04 ms, signal
 * strobe after 5.1), polled every 10 ms or so from any moment: each event must have
 * the strobes of one cycle, its word and the one before. */
/* Polled every 20 ms, as when a sleep of 10 ms lasts two ticks: before, one event out of
 * four had the strobes of two cycles, without any error. */
static void testSlowPolling()
{
    int mixed = 0;
    for (int run = 0; run < 40; run++) {
        SimAdc adc;
        HiAdc mon(adc, 0), cal(adc, 0x100);
        std::string error;
        mon.init(true, &error);
        cal.init(true, &error);
        EventPairing pairing;
        double t = run * 0.5;
        int nextCal = 1, nextMon = 1;
        for (int n = 0; n < 1000; n++) {
            t += run % 2 ? 20.006 : n % 7 ? 10.003 : 20.006;    /* always, or now and then */
            for (;;) {
                double c = nextCal * 20.0 + 0.04, m = nextMon * 20.0 + 5.0;
                if (c > t && m > t) break;
                int16_t data[kAdcChannels] = {0};
                bool isCal = c < m;
                data[0] = isCal ? nextCal++ : nextMon++;
                adc.strobe(isCal, data);
            }
            int cycle = (int) floor(t / 20.0);
            HiAdc::Status c = cal.poll(), m = mon.poll();
            int16_t a[kAdcChannels], b[kAdcChannels];
            switch (pairing.poll(cycle % 50 ? 1 + cycle % 2 : 4, c, m, t * 1e-3)) {
            case EventPairing::None: break;
            case EventPairing::Event: cal.read(a); mon.read(b); mixed += a[0] != b[0]; break;
            case EventPairing::ResetCal: cal.reset(); break;
            case EventPairing::ResetMon: mon.reset(); break;
            default: cal.reset(); mon.reset();
            }
        }
    }
    check("no strobes of two cycles, however slow the polling", mixed == 0);
}

static void testPairing()
{
    uint32_t seed = 1;
    int events = 0, wrong = 0, wrongPause = 0, late = 0, resets = 0, lost = 0;
    for (int run = 0; run < 2000; run++) {
        SimAdc adc;
        HiAdc mon(adc, 0), cal(adc, 0x100);
        std::string error;
        mon.init(true, &error);
        cal.init(true, &error);
        EventPairing pairing;
        const double period = 20.53;
        double t = (run % 200) * period / 200, start = t;
        bool swapped = run % 2;                 /* the order must not matter */
        int nextCal = 0, nextMon = 0, last = -1, first = -1;
        while (nextCal * period + 0.04 < t) nextCal++;
        while (nextMon * period + 5.1 < t) nextMon++;
        for (int n = 0; n < 400; n++) {
            seed = seed * 1664525u + 1013904223u;
            t += run / 200 % 2 ? 10.265 : 10.0 + (seed >> 16) % 100 * 0.01;
            if (run / 200 % 3 == 2 && n == 200) t += 7 + (seed >> 8) % 40;       /* a long pause */
            for (;;) {                          /* the strobes up to now, in order */
                double c = nextCal * period + 0.04, m = nextMon * period + 5.1;
                if (c > t && m > t) break;
                int16_t data[kAdcChannels] = {0};
                bool isCal = c < m;
                data[0] = isCal ? nextCal++ : nextMon++;
                adc.strobe(isCal != swapped, data);
            }
            int cycle = (int) floor(t / period);
            uint16_t word = (cycle % 50 ? 1 + cycle % 2 : 4) | (t - cycle * period > 10.2 ? 0xc000 : 0);
            HiAdc &one = swapped ? mon : cal, &two = swapped ? cal : mon;
            HiAdc::Status s1 = one.poll(), s2 = two.poll();
            EventPairing::Action a = pairing.poll(word, s1, s2, t * 1e-3);
            int16_t d1[kAdcChannels], d2[kAdcChannels];
            switch (a) {
            case EventPairing::Event: {
                one.read(d1); two.read(d2);
                int k = d1[0];
                uint16_t is = k % 50 ? 1 + k % 2 : 4, was = (k - 1) % 50 ? 1 + (k - 1) % 2 : 4;
                if (d2[0] != k || (pairing.at() & kTswMask) != is || (pairing.before() & kTswMask) != was)
                    (run / 200 % 3 == 2 && n >= 200 ? wrongPause : wrong)++;
                if (first < 0 && t - start > 5 * period) late++;
                if (first < 0) first = k;
                if (last >= 0) lost += k - last - 1;
                last = k;
                events++;
                break;
            }
            case EventPairing::ResetCal: one.reset(); resets++; break;
            case EventPairing::ResetMon: two.reset(); resets++; break;
            case EventPairing::None: break;
            default: one.reset(); two.reset();
            }
        }
    }
    printf("     %d events, %d wrong, %d wrong after a pause, %d lost, %d resynchronized\n", events, wrong, wrongPause, lost, resets);
    check("strobes and timing word of the same cycle", events > 350000 && wrong == 0);
    /* a poll late by 5 ms or more that comes just in the 0.04 ms between the change of
     * the word and the strobe can't be recognized: 2 events each time */
    check("the same after a pause of the polling", wrongPause <= 6);
    check("starts within 5 cycles from any moment", late == 0 && resets > 0);
}

/* counter 2.7% fast as on dante064, answers with 1 ms of noise */
static void testClock()
{
    const double fast = 1.0265;
    const int64_t s = 1000000000LL, epoch = 1800000000LL * s;
    const double guesses[] = {1.0 / fast, 1.0};         /* tick right / no guess at all */
    for (int g = 0; g < 2; g++) {
        ClockModel m(guesses[g]);
        uint32_t seed = 7;
        double worst = 0.0, holdover = 0.0;
        bool forward = true;
        int64_t last = 0;
        int next = 0;
        for (int t = 0; t < 4 * 3600; t++) {            /* true seconds */
            int64_t c = (int64_t) (t * fast * 1e9) + 5 * s, now = epoch + t * s;
            bool answers = t < 2 * 3600 || t > 3 * 3600;         /* an hour without */
            if (t == next) {
                seed = seed * 1664525u + 1013904223u;
                if (answers) m.sync(c, now + (int) ((seed >> 16) % 2001) * 1000 - 1000000);
                next += t < 60 ? 15 : 60;
            }
            int64_t mine = m.now(c);
            double error = fabs((double) (mine - now) * 1e-9);
            if (t > 600 && answers) worst = error > worst ? error : worst;
            if (!answers) holdover = error > holdover ? error : holdover;
            if (t > 600 && mine <= last) forward = false;
            last = mine;
        }
        printf("     worst error %.4f s, %.4f s in an hour without servers, rate %.6f\n", worst,
               holdover, m.rate());
        check(g ? "clock: also from a wrong rate" : "clock: time and rate", worst < 0.01 &&
              fabs(m.rate() * fast - 1.0) < 5e-6 && forward);
        check("clock: an hour without servers", holdover < 0.05);
    }
    ClockModel m(1.0);
    m.sync(0, epoch);
    m.sync(60 * s, epoch + 60 * s);
    check("clock: one wrong answer is not used", m.sync(120 * s, epoch + 500 * s) == ClockModel::Suspect &&
          m.now(120 * s) == epoch + 120 * s && m.sync(180 * s, epoch + 180 * s) == ClockModel::Slewed);
    check("clock: a confirmed change is", m.sync(240 * s, epoch + 740 * s) == ClockModel::Suspect &&
          m.sync(300 * s, epoch + 800 * s) == ClockModel::Stepped && m.now(300 * s) == epoch + 800 * s);
}

int main(int argc, char **argv)
{
    std::string dir = argc > 1 ? argv[1] : "tests/data", error, line;
    GainTable bergoz, toroids;
    double trim[kMonitors] = {0}, b[kMonitors] = {0}, t[kMonitors] = {0};

    testPairing();
    testSlowPolling();
    testClock();

    /* calibration files */
    check("Bergoz table", parseGainTable(slurp(dir + "/WCMCalBergoz"), &bergoz, &error) &&
                              bergoz.rows == 7);
    check("toroid table", parseGainTable(slurp(dir + "/WCMCalToroids"), &toroids, &error));
    check("trim factors", parseTrim(slurp(dir + "/WCMTrimFactors"), trim, &error) &&
                              trim[0] == 7.213 && trim[8] == 6.949);
    check("20 dB row", bergoz.find(20, b) && toroids.find(20, t) && b[0] == 0.549 && b[8] == 0.428);
    double x[kMonitors];
    check("no 14 dB row", !bergoz.find(14, x));
    check("bad files refused", !parseGainTable("", &bergoz, &error) &&
                                   !parseGainTable("6 1 2 3\n", &bergoz, &error) &&
                                   !parseGainTable("6 1 1 1 1 0 1 1 1 1\n", &bergoz, &error) &&
                                   !parseTrim("1 2 3 4 5 6 7 8 x\n", trim, &error) &&
                                   bergoz.rows == 7);

    /* charges published by DEVIL613: a whole number of counts through our formula */
    std::istringstream charges(slurp(dir + "/dcs_charges_20261223.txt"));
    int compared = 0, wrong = 0;
    while (std::getline(charges, line)) {
        int mode, state;
        std::istringstream in(line);
        if (line[0] == '#' || !(in >> mode >> state)) continue;
        double q[kMonitors];
        for (int m = 0; m < kMonitors; m++) in >> q[m];
        if (q[0] == 11.0) continue;             /* never acquired: default of the VI */
        for (int m = 0; m < kMonitors; m++) {
            double factor = b[m] * t[m], counts = floor(q[m] * factor / adcScale(true) + 0.5);
            compared++;
            wrong += counts < 1 || fabs(toCharge(-counts * adcScale(true), factor) - q[m]) > 1e-12;
        }
    }
    check("charges equal to those of DEVIL613", compared == 63 && wrong == 0);
    check("no factor, no charge", isnan(toCharge(1.0, 0.0)) && isnan(calibrationRatio(1, 0, 1)));
    check("calibration ratio", fabs(calibrationRatio(-3.0, 6.0, 0.5) - 1.0) < 1e-12);

    /* wiring of the DCS database */
    std::istringstream wiring(slurp(dir + "/dcs_wiring.txt"));
    compared = wrong = 0;
    while (std::getline(wiring, line)) {
        int m, l, port, bit, wide;
        std::istringstream in(line);
        if (line[0] == '#' || !(in >> m >> l >> port >> bit >> wide)) continue;
        LinePosition p = linePosition(m, l);
        compared++;
        wrong += p.port != port || p.bit != bit || wide != (port % 2 == 0);
    }
    check("72 lines wired as in the DCS", compared == 72 && wrong == 0);

    /* gains */
    uint8_t bits = 0;
    bool ok = true;
    for (int i = 0; i < kGains; i++) ok = ok && gainToBits(kGainDb[i], &bits) && bitsToGain(bits) == kGainDb[i];
    check("legal gains", ok);
    check("20 dB is 0 + 20", gainToBits(20, &bits) && bits == 0x21);
    check("other gains refused", !gainToBits(0, &bits) && !gainToBits(14, &bits) &&
                                     bitsToGain(0) == -1 && bitsToGain(0x3f) == -1);

    /* timing: every word against decodeTSW() of the C program */
    ok = true;
    for (unsigned w = 0; w < 0x10000; w++) {
        int state = w & 8 ? 1 : w & 0x10 ? 2 : (w & 0x304) == 4 ? 0
                    : (w & 0x304) == 0x100 || (w & 0x304) == 0x200 || (w & 0x304) == 0x104 ||
                      (w & 0x304) == 0x204 ? 3 : -1;
        Timing d = decodeTsw(w);
        ok = ok && d.state == state && d.mode == ((w >> 6) & 1);
    }
    check("timing word", ok);
    ok = true;
    for (int s = 0; s < kStates; s++)
        for (int m = 0; m < kModes; m++) {
            Timing d = decodeTsw(forceTsw(0xffff, s, m));
            ok = ok && d.state == s && d.mode == m;
            d = decodeTsw(forceTsw(m ? 0x40 : 0, s, -1));
            ok = ok && d.state == s && d.mode == m;
            d = decodeTsw(forceTsw(m ? 0x10 : 0x50, -1, m));
            ok = ok && d.state == 2 && d.mode == m;
        }
    check("forced timing", ok && forceTsw(0x1234, -1, -1) == 0x1234);
    check("monitors on the path", monitorsOnPath(0, 0) == 0x100 && monitorsOnPath(2, 0) == 0x128 &&
                                      monitorsOnPath(3, 0) == 0x0b5 && monitorsOnPath(3, 1) == 0x02e &&
                                      monitorsOnPath(-1, 0) == 0);

    /* ADC */
    SimAdc board;
    HiAdc mon(board, 0x000), cal(board, 0x100);
    int16_t in[kAdcChannels], out[kAdcChannels];
    for (int i = 0; i < kAdcChannels; i++) in[i] = i % 2 ? -2048 + i : 100 * i;
    check("ADC init", mon.init(true, &error) && cal.init(true, &error) && mon.poll() == HiAdc::Waiting);
    ok = true;
    for (int n = 0; n < 3; n++) {
        in[3] = (int16_t) -n;
        board.strobe(0, in);
        ok = ok && mon.poll() == HiAdc::Ready && cal.poll() == HiAdc::Waiting && mon.read(out) &&
             memcmp(in, out, sizeof in) == 0 && mon.poll() == HiAdc::Waiting;
    }
    check("events: channel order, sign, tracking", ok);
    board.strobe(0, in);
    board.strobe(0, in);
    check("overrun and recovery", mon.poll() == HiAdc::Overrun && mon.reset() &&
                                      mon.poll() == HiAdc::Waiting);
    board.strobe(0, in);
    check("event after the recovery", mon.poll() == HiAdc::Ready && mon.read(out) &&
                                          memcmp(in, out, sizeof in) == 0);
    board.swapped = true;
    check("swapped bytes noticed", !mon.init(true, &error) && error.find("swapped") != std::string::npos);
    board.present = false;
    check("missing ADC", mon.poll() == HiAdc::BusError && !mon.init(true, &error) && !mon.read(out));

    /* gain lines */
    SimCarrier vmio;
    LineCarrier lines(vmio);
    uint8_t set[kMonitors], got[kMonitors];
    memset(set, 0x21, sizeof set);
    check("lines init", lines.init(set, &error) && lines.read(got) && memcmp(set, got, sizeof set) == 0);
    check("set before they are enabled", vmio.glitches == 0);
    ok = true;
    for (int m = 0; m < kMonitors; m++)
        for (int l = 0; l < kLines; l++) {
            memset(set, 0, sizeof set);
            set[m] = 1 << l;
            ok = ok && lines.write(set) && lines.read(got) && memcmp(set, got, sizeof set) == 0;
            LinePosition p = linePosition(m, l);
            for (int port = 0; port < 8; port++)
                ok = ok && vmio.port(port) == (port == p.port ? 1u << p.bit : 0u);
        }
    check("each line alone on its pin", ok);
    memset(set, 0xff, sizeof set);
    check("init with any state of the board", lines.write(set) && lines.init(set, &error) &&
                                                  lines.read(got) && memcmp(set, got, sizeof set) == 0);
    ok = true;
    for (int n = 0; n < 500; n++) {
        for (int m = 0; m < kMonitors; m++) set[m] = (uint8_t) (n * 37 + m * 11);
        ok = ok && lines.init(set, &error) && lines.read(got) && memcmp(set, got, sizeof set) == 0;
    }
    check("500 set ups with noisy readings", ok && lines.rereads > 100);
    check("pause between the accesses", vmio.tooFast == 0);
    vmio.present = false;
    check("missing carrier", !lines.init(set, &error) && !lines.read(got));

    printf("%s\n", failures ? "FAILED" : "all passed");
    return failures != 0;
}
