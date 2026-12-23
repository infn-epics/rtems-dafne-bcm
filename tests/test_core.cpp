/* Host test of the core: test_core <directory of the DCS records and files> */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include <fstream>
#include <sstream>
#include <string>

#include "bcmCore.h"
#include "bcmSim.h"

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

int main(int argc, char **argv)
{
    std::string dir = argc > 1 ? argv[1] : "tests/data", error, line;
    GainTable bergoz, toroids;
    double trim[kMonitors] = {0}, b[kMonitors] = {0}, t[kMonitors] = {0};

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
