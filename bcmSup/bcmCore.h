/*
 * LINAC beam charge monitors of dante064: hardware access and processing.
 *
 * One module for what were two programs: wcproto_server (C: timing word, ADCs,
 * charge, sums) and DEVIL613 (LabVIEW: calibration tables, gain lines, commands).
 * No EPICS dependencies: see tests/test_core.cpp.
 */
#ifndef BCM_CORE_H
#define BCM_CORE_H

#include <stdint.h>

#include <string>

namespace bcm {

const int kMonitors = 9;                /* ADC channels 0..8 */
const int kAdcChannels = 16;
const int kStates = 4;                  /* LSP, LBT, LAC, AMR */
const int kModes = 2;                   /* 0 electrons, 1 positrons */
const int kLines = 8;                   /* digital lines of a Bergoz module */
const int kGains = 7;

extern const char *const kMonitorName[kMonitors];
extern const int kGainDb[kGains];

/* A window on the VME bus; false on a bus error */
class BusIo {
public:
    virtual ~BusIo() {}
    virtual bool read16(unsigned offset, uint16_t *value) = 0;
    virtual bool write16(unsigned offset, uint16_t value) = 0;
    virtual bool read8(unsigned offset, uint8_t *value) = 0;
    virtual bool write8(unsigned offset, uint8_t value) = 0;
    /* pause for the chips that need one between two accesses */
    virtual void settle() {}
};

/* ---- timing state word, A16 0x0000 ---- */

const uint16_t kTswMask = 0x3fff;
struct Timing { int state, mode; };     /* state -1: no beam */
Timing decodeTsw(uint16_t tsw);
/* the word as wcproto_server built it for a forced state / mode; -1: not forced */
uint16_t forceTsw(uint16_t tsw, int state, int mode);
/* monitors the beam goes through, bit n = monitor n: only these are summed */
unsigned monitorsOnPath(int state, int mode);

/* ---- GreenSpring IP-HiADC, 16 channels, external strobe ---- */

class HiAdc {
public:
    enum Status { Waiting, Partial, Ready, Overrun, BusError };
    HiAdc(BusIo &io, unsigned offset) : io_(io), offset_(offset) {}
    /* as HiADC_initForFullRead.vi; false: see error */
    bool init(bool range10V, std::string *error);
    Status poll();
    bool read(int16_t counts[kAdcChannels]);
    bool reset();                       /* all channels back to tracking */
private:
    BusIo &io_;
    unsigned offset_;
};

/* Which readings of the two ADCs and of the timing word belong together. Measured
 * on dante064, in ms of the 50 Hz cycle: the word changes at 0, the calibration ADC
 * strobes at 0.04 and the signal ADC at 5.1; then all stays the same until the next
 * cycle. The word changes at every cycle, so two strobes with different words are
 * not of the same cycle. The order of the two ADCs does not matter. */
class EventPairing {
public:
    enum Action {
        None,
        Event,          /* read both ADCs: before() and at() are its words */
        ResetCal, ResetMon,     /* that ADC holds the cycle before the one of the other */
        Overrun, TimedOut, Skip,        /* reset both; Skip: word before not known, or
                                         * polled too late to be sure of the cycle */
        BusError
    };
    EventPairing() { restart(); }
    void restart();                     /* after a reset of the ADCs */
    /* the word has to be read before the status of the ADCs */
    Action poll(uint16_t tsw, HiAdc::Status cal, HiAdc::Status mon, double now);
    uint16_t before() const { return eventBefore_; }    /* as the C program */
    uint16_t at() const { return eventAt_; }
private:
    uint16_t before_, first_, eventBefore_, eventAt_;
    bool haveBefore_, fresh_;           /* fresh_: before_ not from an event */
    bool waiting_, calFirst_;           /* waiting_: one ADC only has data */
    double since_, last_;
};
/* s between two polls. A signal strobe waits 14.9 ms for the calibration strobe of the
 * next cycle: polled later than that, the two look like one event. */
const double kLatePoll = 0.0135;

/* ---- gain, inversion and calibration lines: VMIO14 on an OR VMIO12 carrier ---- */

enum Line { LineGain = 0, LineInvert = 6, LineCal = 7 };
struct LinePosition { int port, bit; };
/* 72 consecutive lines, 12 on the even ports and 8 on the odd ones */
LinePosition linePosition(int monitor, int line);

bool gainToBits(int dB, uint8_t *bits);     /* bits 0-5; false: not a legal gain */
int bitsToGain(uint8_t bits);               /* -1: not a legal pattern */

class LineCarrier {
public:
    explicit LineCarrier(BusIo &io) : rereads(0), io_(io) {}
    /* resets the four CIOs and sets all the ports as outputs. The lines get the
     * values of lines[] (bit n = line n of the monitor) before they are enabled. */
    bool init(const uint8_t lines[kMonitors], std::string *error);
    bool write(const uint8_t lines[kMonitors]);
    bool read(uint8_t lines[kMonitors]);
    unsigned rereads;                   /* readings that differed from the one before */
private:
    /* On dante064 the board gives wrong data when the accesses follow at full bus
     * speed (13 set ups out of 14), and an extra bit now and then also when they
     * are slow (2 readings out of 300). So: a pause after each access, and a value
     * is good when three readings in a row are equal. */
    enum { Same = 3, MaxReads = 30 };
    bool get(unsigned offset, uint8_t *value);
    bool stable(unsigned offset, int reg, uint8_t *value);  /* reg < 0: a data port */
    bool put(unsigned offset, uint8_t value);
    bool writeReg(unsigned cio, uint8_t reg, uint8_t value);
    bool readReg(unsigned cio, uint8_t reg, uint8_t *value);
    BusIo &io_;
};

/* ---- calibration files of the DCS (prefs/WCM) ---- */

struct GainTable {
    GainTable() : rows(0) {}
    enum { MaxRows = 16 };
    int rows;
    double gain[MaxRows], factor[MaxRows][kMonitors];
    bool find(int dB, double factor[kMonitors]) const;
};
bool parseGainTable(const std::string &text, GainTable *table, std::string *error);
bool parseTrim(const std::string &text, double trim[kMonitors], std::string *error);

/* ---- processing ---- */

double adcScale(bool range10V);             /* V per count */

struct Totals {                             /* the histograms of the C program */
    Totals() { clear(); }
    void clear();
    double charge[kModes][kStates][kMonitors];      /* nC */
    int events[kModes][kStates];
};

/* charge in nC, always positive as in the C program; NaN without a factor */
double toCharge(double volts, double factor);
/* calibration signal / expected charge, a pure number; NaN without factors */
double calibrationRatio(double volts, double trim, double factor);

} /* namespace bcm */
#endif
