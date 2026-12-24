#include "bcmCore.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <limits>
#include <sstream>
#include <vector>

namespace bcm {

const char *const kMonitorName[kMonitors] = {"TE001", "TP001", "TT002", "TL001", "TR001",
                                             "TT001", "TB002", "TE002", "TM001"};
const int kGainDb[kGains] = {6, 12, 18, 20, 26, 32, 40};

/* first stage 0/6/12/20 dB on bits 0-3, second stage 6/20 dB on bits 4-5:
 * table of BergozGainManager.vi for both stages (26 dB is 6 + 20) */
static const uint8_t kGainBits[kGains] = {0x11, 0x12, 0x14, 0x21, 0x22, 0x24, 0x28};

/* ---- timing ---- */

Timing decodeTsw(uint16_t tsw)
{
    Timing t;
    uint16_t ring = tsw & 0x0304;
    if (tsw & 0x0008) t.state = 1;
    else if (tsw & 0x0010) t.state = 2;
    else if (ring == 0x0004) t.state = 0;
    else if (ring == 0x0100 || ring == 0x0200 || ring == 0x0104 || ring == 0x0204) t.state = 3;
    else t.state = -1;
    t.mode = tsw & 0x0040 ? 1 : 0;
    return t;
}

uint16_t forceTsw(uint16_t tsw, int state, int mode)
{
    static const uint16_t bits[kStates] = {0x0004, 0x0008, 0x0010, 0x0200};
    if (state < 0 && mode < 0) return tsw;
    /* only the mode forced: the C program lost the state, here it is kept */
    uint16_t forced = state < 0 ? tsw & ~0x0040 : bits[state];
    if (mode < 0 ? tsw & 0x0040 : mode == 1) forced |= 0x0040;
    return forced;
}

unsigned monitorsOnPath(int state, int mode)
{
    /* chSel_e and chSel_p of WCMProto_32.c */
    static const unsigned path[kModes][kStates] = {
        {1u << 8, 1u << 8 | 1u << 6, 1u << 8 | 1u << 5 | 1u << 3,
         1u << 4 | 1u << 5 | 1u << 2 | 1u << 0 | 1u << 7},
        {1u << 8, 1u << 8 | 1u << 6, 1u << 8 | 1u << 5 | 1u << 4,
         1u << 3 | 1u << 5 | 1u << 2 | 1u << 1},
    };
    if (state < 0 || state >= kStates || mode < 0 || mode >= kModes) return 0;
    return path[mode][state];
}

/* ---- HiADC ---- */

enum { ADC_RDH1 = 0x00, ADC_SCSR = 0x40, ADC_CR = 0x42, ADC_SER = 0x50 };
enum { ADC_HELD = 0x0f00, ADC_STROBED = 0xf000 };
enum { ADC_SW_RESET = 0x10, ADC_TRACK = 0x20, ADC_SIGN_5V = 0x04, ADC_SIGN_10V = 0x06,
       ADC_STROBE_EXT = 0xaa };

bool HiAdc::init(bool range10V, std::string *error)
{
    uint16_t strobe, held;
    *error = "no answer";
    if (!io_.read16(offset_ + ADC_SCSR, &held) ||
        !io_.write16(offset_ + ADC_SCSR, ADC_SW_RESET) ||
        !io_.write16(offset_ + ADC_CR, range10V ? ADC_SIGN_10V : ADC_SIGN_5V) ||
        !io_.write16(offset_ + ADC_SCSR, ADC_TRACK) ||
        !io_.write16(offset_ + ADC_RDH1, 0xffff) ||     /* selects channel 1 */
        !io_.write16(offset_ + ADC_SER, ADC_STROBE_EXT) ||
        !io_.read16(offset_ + ADC_SER, &strobe))
        return false;
    if ((strobe & 0xff) != ADC_STROBE_EXT) {
        char text[80];
        snprintf(text, sizeof text, "strobe register reads 0x%04x, not 0x00aa%s", strobe,
                 (strobe >> 8) == ADC_STROBE_EXT ? " (bytes swapped)" : "");
        *error = text;
        return false;
    }
    error->clear();
    return true;
}

HiAdc::Status HiAdc::poll()
{
    uint16_t status;
    if (!io_.read16(offset_ + ADC_SCSR, &status)) return BusError;
    if (status & ADC_STROBED) return Overrun;
    if ((status & ADC_HELD) == ADC_HELD) return Ready;
    return status & ADC_HELD ? Partial : Waiting;
}

bool HiAdc::read(int16_t counts[kAdcChannels])
{
    /* Each access returns the channel selected by the one before and selects the
     * next. 0x38-0x3e also put a group of four channels back to tracking; the
     * last one selects channel 1 for the next event. */
    static const uint8_t address[kAdcChannels] = {0x02, 0x04, 0x06, 0x08, 0x0a, 0x0c, 0x0e, 0x10,
                                                  0x12, 0x14, 0x16, 0x38, 0x3a, 0x3c, 0x3e, 0x00};
    for (int i = 0; i < kAdcChannels; i++) {
        uint16_t value;
        if (!io_.read16(offset_ + address[i], &value)) return false;
        counts[i] = (int16_t) value;
    }
    return true;
}

bool HiAdc::reset() { return io_.write16(offset_ + ADC_SCSR, ADC_TRACK); }

/* ---- event pairing ---- */

const double kStrobeTimeout = 0.05;     /* s, one ADC only */

void EventPairing::restart()
{
    before_ = first_ = eventBefore_ = eventAt_ = 0;
    haveBefore_ = fresh_ = waiting_ = calFirst_ = false;
    since_ = 0.0;
    last_ = -1.0;
}

EventPairing::Action EventPairing::poll(uint16_t tsw, HiAdc::Status cal, HiAdc::Status mon, double now)
{
    bool late = last_ >= 0.0 && now - last_ > kLatePoll;
    if (cal == HiAdc::BusError || mon == HiAdc::BusError) { restart(); return BusError; }
    if (cal == HiAdc::Overrun || mon == HiAdc::Overrun) { restart(); return Overrun; }
    last_ = now;
    if (cal == HiAdc::Waiting && mon == HiAdc::Waiting) {
        /* only the first time: later it could be the word of the next strobe */
        if (!haveBefore_) {
            before_ = tsw;
            haveBefore_ = fresh_ = true;
        }
        waiting_ = false;
        return None;
    }
    if (cal == HiAdc::Ready && mon == HiAdc::Ready) {
        if (waiting_ && ((tsw ^ first_) & kTswMask)) {
            /* the first ADC has the cycle before: its data go, the other waits for it */
            Action action = calFirst_ ? ResetCal : ResetMon;
            before_ = first_;
            haveBefore_ = true;
            fresh_ = false;
            first_ = tsw;
            calFirst_ = !calFirst_;
            since_ = now;
            return action;
        }
        /* fresh and equal: taken in the 0.04 ms between the change and the strobe */
        bool known = haveBefore_ && !(fresh_ && !((tsw ^ before_) & kTswMask)) &&
                     !(late && !waiting_);      /* waiting_: the order was seen */
        eventBefore_ = before_;
        eventAt_ = before_ = tsw;       /* now it is the word before the next event */
        haveBefore_ = true;
        fresh_ = waiting_ = false;
        return known ? Event : Skip;
    }
    if (!waiting_) {
        waiting_ = true;
        calFirst_ = cal != HiAdc::Waiting;
        first_ = tsw;
        since_ = now;
    } else if (now - since_ > kStrobeTimeout) {
        restart();
        return TimedOut;
    }
    return None;
}

/* ---- digital lines ---- */

const unsigned kCios = 4, kPorts = 8;
enum { CIO_STRIDE = 0x40, CIO_C = 0x01, CIO_B = 0x11, CIO_A = 0x21, CIO_CTRL = 0x31 };
/* Z8536 registers; the direction register follows the polarity one */
enum { MICR = 0x00, MCCR = 0x01, C_POLARITY = 0x05, A_POLARITY = 0x22, B_POLARITY = 0x2a };
enum { MCCR_ENABLE_ABC = 0x94 };

LinePosition linePosition(int monitor, int line)
{
    /* TM001 has the first eight lines, TE001 the last ones */
    int n = (kMonitors - 1 - monitor) * kLines + line;
    LinePosition p;
    p.port = n / 20 * 2;
    p.bit = n % 20;
    if (p.bit >= 12) { p.port++; p.bit -= 12; }
    return p;
}

bool gainToBits(int dB, uint8_t *bits)
{
    for (int i = 0; i < kGains; i++)
        if (kGainDb[i] == dB) { *bits = kGainBits[i]; return true; }
    return false;
}

int bitsToGain(uint8_t bits)
{
    if ((bits & 0x3f) == 0x18) return 26;       /* 20 + 6, the other way to have it */
    for (int i = 0; i < kGains; i++)
        if (kGainBits[i] == (bits & 0x3f)) return kGainDb[i];
    return -1;
}

static void toPorts(const uint8_t lines[kMonitors], uint16_t ports[kPorts])
{
    memset(ports, 0, kPorts * sizeof *ports);
    for (int m = 0; m < kMonitors; m++)
        for (int l = 0; l < kLines; l++) {
            LinePosition p = linePosition(m, l);
            if (lines[m] >> l & 1) ports[p.port] |= 1u << p.bit;
        }
}

bool LineCarrier::get(unsigned offset, uint8_t *value)
{
    bool ok = io_.read8(offset, value);
    io_.settle();
    return ok;
}

bool LineCarrier::put(unsigned offset, uint8_t value)
{
    bool ok = io_.write8(offset, value);
    io_.settle();
    return ok;
}

bool LineCarrier::writeReg(unsigned cio, uint8_t reg, uint8_t value)
{
    unsigned ctrl = cio * CIO_STRIDE + CIO_CTRL;
    return put(ctrl, reg) && put(ctrl, value);
}

bool LineCarrier::stable(unsigned offset, int reg, uint8_t *value)
{
    int same = 0;
    for (int n = 0; n < MaxReads && same < Same; n++) {
        uint8_t v;
        if ((reg >= 0 && !put(offset, reg)) || !get(offset, &v)) return false;
        if (n && v != *value) { rereads++; same = 0; }
        *value = v;
        same++;
    }
    return same >= Same;
}

bool LineCarrier::readReg(unsigned cio, uint8_t reg, uint8_t *value)
{
    return stable(cio * CIO_STRIDE + CIO_CTRL, reg, value);
}

bool LineCarrier::init(const uint8_t lines[kMonitors], std::string *error)
{
    static const uint8_t polarity[3] = {A_POLARITY, B_POLARITY, C_POLARITY};
    uint8_t v;
    *error = "no answer";
    for (unsigned cio = 0; cio < kCios; cio++) {
        unsigned ctrl = cio * CIO_STRIDE + CIO_CTRL;
        /* VMIO12Reset.vi: works whatever the state of the register pointer */
        if (!get(ctrl, &v) || !put(ctrl, MICR) || !get(ctrl, &v) ||
            !writeReg(cio, MICR, 1) || !put(ctrl, 0))
            return false;
        for (int i = 0; i < 3; i++) {           /* not inverting, all outputs */
            uint8_t mask = polarity[i] == C_POLARITY ? 0x0f : 0xff, p, d;
            if (!writeReg(cio, polarity[i], 0) || !writeReg(cio, polarity[i] + 1, 0) ||
                !readReg(cio, polarity[i], &p) || !readReg(cio, polarity[i] + 1, &d))
                return false;
            if ((p & mask) || (d & mask)) {
                char text[80];
                snprintf(text, sizeof text, "setup of CIO %u port %c reads 0x%02x 0x%02x, not 0", cio,
                         "ABC"[i], p, d);
                *error = text;
                return false;
            }
        }
    }
    if (!write(lines)) return false;
    for (unsigned cio = 0; cio < kCios; cio++) {
        if (!writeReg(cio, MCCR, MCCR_ENABLE_ABC) || !readReg(cio, MCCR, &v)) return false;
        if (v != MCCR_ENABLE_ABC) {
            char text[80];
            snprintf(text, sizeof text, "CIO %u not enabled, reads 0x%02x", cio, v);
            *error = text;
            return false;
        }
    }
    error->clear();
    return true;
}

bool LineCarrier::write(const uint8_t lines[kMonitors])
{
    uint16_t ports[kPorts];
    toPorts(lines, ports);
    for (unsigned cio = 0; cio < kCios; cio++) {
        unsigned base = cio * CIO_STRIDE;
        /* port C: the high nibble is a write mask, 0 writes all four bits */
        if (!put(base + CIO_A, ports[2 * cio] & 0xff) ||
            !put(base + CIO_C, ports[2 * cio] >> 8 & 0x0f) ||
            !put(base + CIO_B, ports[2 * cio + 1] & 0xff))
            return false;
    }
    return true;
}

bool LineCarrier::read(uint8_t lines[kMonitors])
{
    uint16_t ports[kPorts];
    for (unsigned cio = 0; cio < kCios; cio++) {
        unsigned base = cio * CIO_STRIDE;
        uint8_t a, b, c;
        if (!stable(base + CIO_A, -1, &a) || !stable(base + CIO_C, -1, &c) ||
            !stable(base + CIO_B, -1, &b))
            return false;
        ports[2 * cio] = a | (c & 0x0f) << 8;
        ports[2 * cio + 1] = b;
    }
    for (int m = 0; m < kMonitors; m++) {
        lines[m] = 0;
        for (int l = 0; l < kLines; l++) {
            LinePosition p = linePosition(m, l);
            lines[m] |= (ports[p.port] >> p.bit & 1) << l;
        }
    }
    return true;
}

/* ---- calibration files ---- */

/* rows of numbers; '#' starts a comment line */
static bool parseRows(const std::string &text, size_t columns,
                      std::vector<std::vector<double> > *rows, std::string *error)
{
    std::istringstream in(text);
    std::string line;
    rows->clear();
    for (int n = 1; std::getline(in, line); n++) {
        size_t first = line.find_first_not_of(" \t\r");
        if (first == std::string::npos || line[first] == '#') continue;
        std::vector<double> row;
        const char *p = line.c_str();
        for (;;) {
            char *end;
            p += strspn(p, " \t\r");
            if (!*p) break;
            double x = strtod(p, &end);
            if (end == p || !(fabs(x) < 1e9)) { row.clear(); break; }
            row.push_back(x);
            p = end;
        }
        if (row.size() != columns) {
            char message[64];
            snprintf(message, sizeof message, "line %d: %u numbers expected", n, (unsigned) columns);
            *error = message;
            return false;
        }
        rows->push_back(row);
    }
    if (rows->empty()) { *error = "no data"; return false; }
    return true;
}

bool GainTable::find(int dB, double out[kMonitors]) const
{
    for (int r = 0; r < rows; r++)
        if (fabs(gain[r] - dB) < 0.5) {
            memcpy(out, factor[r], sizeof factor[r]);
            return true;
        }
    return false;
}

bool parseGainTable(const std::string &text, GainTable *table, std::string *error)
{
    std::vector<std::vector<double> > rows;
    if (!parseRows(text, kMonitors + 1, &rows, error)) return false;
    if (rows.size() > GainTable::MaxRows) { *error = "too many rows"; return false; }
    GainTable t;
    for (size_t r = 0; r < rows.size(); r++) {
        t.gain[r] = rows[r][0];
        for (int m = 0; m < kMonitors; m++) {
            t.factor[r][m] = rows[r][m + 1];
            if (!(t.factor[r][m] > 0.0)) { *error = "factors must be positive"; return false; }
        }
    }
    t.rows = (int) rows.size();
    *table = t;
    return true;
}

bool parseTrim(const std::string &text, double trim[kMonitors], std::string *error)
{
    std::vector<std::vector<double> > rows;
    if (!parseRows(text, kMonitors, &rows, error)) return false;
    if (rows.size() != 1) { *error = "one row expected"; return false; }
    for (int m = 0; m < kMonitors; m++)
        if (!(rows[0][m] > 0.0)) { *error = "factors must be positive"; return false; }
    for (int m = 0; m < kMonitors; m++) trim[m] = rows[0][m];
    return true;
}

/* ---- processing ---- */

/* the sign takes one of the 12 bits */
double adcScale(bool range10V) { return (range10V ? 10.0 : 5.0) / 2048.0; }

void Totals::clear()
{
    memset(charge, 0, sizeof charge);
    memset(events, 0, sizeof events);
}

double toCharge(double volts, double factor)
{
    return factor > 0.0 ? fabs(volts / factor) : std::numeric_limits<double>::quiet_NaN();
}

double calibrationRatio(double volts, double trim, double factor)
{
    return factor > 0.0 && trim > 0.0 ? fabs(volts / (trim * factor))
                                      : std::numeric_limits<double>::quiet_NaN();
}

} /* namespace bcm */
