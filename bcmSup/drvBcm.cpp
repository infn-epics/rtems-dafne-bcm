/*
 * LINAC beam charge monitors of dante064: asyn port driver.
 * Replaces both programs of that CPU, the C acquisition server (wcproto_server)
 * and DEVIL613 (LabVIEW, classes WCM and BCM).
 *
 * One thread owns the hardware: it waits for the ADC strobes, publishes the
 * charges and executes the commands, which the records only queue. Asyn address
 * = monitor 0..8, which is also its ADC channel.
 */
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <string>
#include <vector>

#include <asynPortDriver.h>
#include <epicsExport.h>
#include <epicsStdio.h>
#include <epicsString.h>
#include <epicsThread.h>
#include <epicsTime.h>
#include <errlog.h>
#include <initHooks.h>
#include <iocsh.h>

#if defined(__rtems__) || defined(vxWorks)
#define BCM_VME 1
#include <devLib.h>
#endif
#ifdef __rtems__
#include <rtems.h>
#include <rtems/counter.h>
#endif

#include "bcmCore.h"
#include "bcmSim.h"
#include "ntpClock.h"

using namespace bcm;

namespace {

const double kRetryPeriod = 5.0;        /* s, set up of a board that is off line */
const uint32_t kSettle = 5000;          /* ns, between accesses to the gain lines */
const int kSetups = 3;                  /* attempts before an error */
const int kDefaultGain = 20;            /* dB, as initHWBCM.vi */
const int kHistory = 1000;              /* events */

#ifdef BCM_VME
/* bus errors are detected: on a PC they read as 0xff */
class VmeWindow : public BusIo {
public:
    explicit VmeWindow(volatile void *base) : base_((volatile char *) base) {}
    bool read16(unsigned o, uint16_t *v) { return devReadProbe(2, base_ + o, v) == 0; }
    bool write16(unsigned o, uint16_t v) { return devWriteProbe(2, base_ + o, &v) == 0; }
    bool read8(unsigned o, uint8_t *v) { return devReadProbe(1, base_ + o, v) == 0; }
    bool write8(unsigned o, uint8_t v) { return devWriteProbe(1, base_ + o, &v) == 0; }
    void settle()
    {
#ifdef __rtems__
        rtems_counter_delay_nanoseconds(kSettle);
#endif
    }
private:
    volatile char *base_;
};
#endif

/* an address that could not be mapped */
class NoWindow : public BusIo {
public:
    bool read16(unsigned, uint16_t *) { return false; }
    bool write16(unsigned, uint16_t) { return false; }
    bool read8(unsigned, uint8_t *) { return false; }
    bool write8(unsigned, uint8_t) { return false; }
};

bool readFile(const std::string &path, std::string *text, std::string *error)
{
    char buffer[2048];
    size_t n;
    FILE *f = fopen(path.c_str(), "r");
    if (!f) { *error = strerror(errno); return false; }
    text->clear();
    while ((n = fread(buffer, 1, sizeof buffer, f)) > 0) text->append(buffer, n);
    bool ok = !ferror(f);
    fclose(f);
    if (!ok) *error = "read error";
    return ok;
}

struct Simulation {
    SimTsw tsw;
    SimAdc adc;
    SimCarrier carrier;
    SimBeam beam;
};

struct Config {
    BusIo *tsw, *adc, *carrier;
    Simulation *sim;
    int monModule, calModule;
    bool range10V, driveLines;
    std::string directory;              /* calibration files */
    double pollPeriod;
};

} /* namespace */

class BcmDriver : public asynPortDriver {
public:
    BcmDriver(const char *port, const Config &config);
    asynStatus writeInt32(asynUser *pasynUser, epicsInt32 value);
    void report(FILE *fp, int details);
    void run();
    void trace(int ms);

private:
    enum Command { CmdInit = 1, CmdLoad = 2, CmdLines = 4, CmdReset = 8 };

    void message(const std::string &text, bool error = false);
    void execute(unsigned commands);
    void loadCalibration();
    void initAdc();
    void initCarrier();
    void checkCarrier();
    void updateFactors();
    void adcFailed(const char *why);
    void discard(int *counters, const int *parameters, int i);
    void poll(double now);
    void process(uint16_t tsw, double now);
    void calibrate(const double volts[kMonitors]);
    void publish(int parameter, const double *values, int n, int addr = 0);
    void publishTotals();
    void publishHistory();
    void housekeeping(double now);
    void simulate(double now);
    int integer(int parameter, int addr = 0)
    {
        int value = 0;
        getIntegerParam(addr, parameter, &value);
        return value;
    }

    Config c_;
    HiAdc mon_, cal_;
    LineCarrier carrier_;
    bool adcOnline_, tswOnline_, carrierOnline_, started_;
    unsigned commands_;                         /* queued, under the port lock */
    uint8_t wanted_[kMonitors], lines_[kMonitors];
    GainTable bergoz_, toroids_;
    bool calibrated_;
    double trim_[kMonitors], factor_[kMonitors], calFactor_[kMonitors];
    EventPairing pairing_;
    Totals totals_;
    double last_[kModes][kStates][kMonitors];
    std::vector<double> history_[kModes][kMonitors];
    int next_[kModes], filled_[kModes];
    bool historyChanged_, totalsChanged_;
    int updates_, lastUpdates_, noBeam_, timeouts_, latePolls_;
    double lastLoop_;
    int overruns_[kModes], mismatches_[kModes];
    double start_, lastEvent_, lastHousekeeping_, lastRetry_, nextShot_, simNext_;
    int16_t simMon_[kAdcChannels], simCal_[kAdcChannels];
    int shots_;
    std::string adcError_, linesError_;         /* already reported */

    /* system, address 0 */
    int pSimulated_, pTswOnline_, pAdcOnline_, pCarrierOnline_, pCalLoaded_, pRereads_, pMessage_, pError_;
    int pLatePolls_, pClockSync_, pClockError_, pClockFast_, pClockAge_;
    int pEnable_, pUpdates_, pNoBeam_, pTimeouts_, pOverruns_[kModes], pMismatches_[kModes];
    int pRate_, pAge_, pTsw_, pState_, pMode_, pForceState_, pForceMode_, pTswAt_;
    int pInit_, pLoad_, pCalibrate_, pCalApply_, pTestPattern_, pReset_, pSumsPaused_;
    int pCharges_, pRawMon_, pRawCal_, pEvents_[kModes];
    /* each monitor */
    int pCharge_, pVolts_, pCalVolts_, pFactor_, pTrim_, pCalFactor_;
    int pByState_[kModes], pSum_[kModes], pHistory_[kModes];
    int pGain_, pGainRbv_, pInvert_, pInvertRbv_, pCal_, pCalRbv_;
};

static void runC(void *arg) { static_cast<BcmDriver *>(arg)->run(); }

BcmDriver::BcmDriver(const char *port, const Config &config)
    : asynPortDriver(port, kMonitors,
                     asynInt32Mask | asynFloat64Mask | asynFloat64ArrayMask | asynOctetMask |
                         asynDrvUserMask,
                     asynInt32Mask | asynFloat64Mask | asynFloat64ArrayMask | asynOctetMask,
                     ASYN_MULTIDEVICE, 1, 0, 0),
      c_(config), mon_(*config.adc, config.monModule * 0x100),
      cal_(*config.adc, config.calModule * 0x100), carrier_(*config.carrier), adcOnline_(false),
      tswOnline_(false), carrierOnline_(false), started_(false), commands_(0), calibrated_(false),
      historyChanged_(false), totalsChanged_(true), updates_(0), lastUpdates_(0), noBeam_(0), timeouts_(0), latePolls_(0),
      lastLoop_(0.0), start_(0.0),
      lastEvent_(-1.0), lastHousekeeping_(0.0), lastRetry_(0.0), nextShot_(0.0), simNext_(0.0),
      shots_(0)
{
    struct { const char *name; asynParamType type; int *index; int value; } params[] = {
        {"SIMULATED", asynParamInt32, &pSimulated_, config.sim != NULL},
        {"TSW_ONLINE", asynParamInt32, &pTswOnline_, 0},
        {"ADC_ONLINE", asynParamInt32, &pAdcOnline_, 0},
        {"CARRIER_ONLINE", asynParamInt32, &pCarrierOnline_, 0},
        {"CAL_LOADED", asynParamInt32, &pCalLoaded_, 0},
        {"LINES_REREADS", asynParamInt32, &pRereads_, 0},
        {"CLOCK_SYNC", asynParamInt32, &pClockSync_, 0},
        {"CLOCK_ERROR", asynParamFloat64, &pClockError_, 0},
        {"CLOCK_FAST", asynParamFloat64, &pClockFast_, 0},
        {"CLOCK_AGE", asynParamFloat64, &pClockAge_, 0},
        {"ERROR", asynParamInt32, &pError_, 0},
        {"ENABLE", asynParamInt32, &pEnable_, 1},
        {"UPDATES", asynParamInt32, &pUpdates_, 0},
        {"NO_BEAM", asynParamInt32, &pNoBeam_, 0},
        {"LATE_POLLS", asynParamInt32, &pLatePolls_, 0},
        {"TIMEOUTS", asynParamInt32, &pTimeouts_, 0},
        {"OVERRUNS_E", asynParamInt32, &pOverruns_[0], 0},
        {"OVERRUNS_P", asynParamInt32, &pOverruns_[1], 0},
        {"MISMATCHES_E", asynParamInt32, &pMismatches_[0], 0},
        {"MISMATCHES_P", asynParamInt32, &pMismatches_[1], 0},
        {"RATE", asynParamFloat64, &pRate_, 0},
        {"AGE", asynParamFloat64, &pAge_, 0},
        {"TSW", asynParamInt32, &pTsw_, 0},
        {"STATE", asynParamInt32, &pState_, 0},
        {"MODE", asynParamInt32, &pMode_, 0},
        {"FORCE_STATE", asynParamInt32, &pForceState_, 0},
        {"FORCE_MODE", asynParamInt32, &pForceMode_, 0},
        {"TSW_AT", asynParamInt32, &pTswAt_, 0},
        {"INIT", asynParamInt32, &pInit_, 0},
        {"LOAD", asynParamInt32, &pLoad_, 0},
        {"CALIBRATE", asynParamInt32, &pCalibrate_, 0},
        {"CAL_APPLY", asynParamInt32, &pCalApply_, 0},
        {"TEST_PATTERN", asynParamInt32, &pTestPattern_, 0},
        {"RESET", asynParamInt32, &pReset_, 0},
        {"SUMS_PAUSED", asynParamInt32, &pSumsPaused_, 0},
        {"CHARGE", asynParamFloat64, &pCharge_, 0},
        {"VOLTS", asynParamFloat64, &pVolts_, 0},
        {"CAL_VOLTS", asynParamFloat64, &pCalVolts_, 0},
        {"FACTOR", asynParamFloat64, &pFactor_, 0},
        {"TRIM", asynParamFloat64, &pTrim_, 0},
        {"CAL_FACTOR", asynParamFloat64, &pCalFactor_, 1},
        {"GAIN", asynParamInt32, &pGain_, kDefaultGain},
        {"GAIN_RBV", asynParamInt32, &pGainRbv_, -1},
        {"INVERT", asynParamInt32, &pInvert_, 0},
        {"INVERT_RBV", asynParamInt32, &pInvertRbv_, 0},
        {"CAL", asynParamInt32, &pCal_, 0},
        {"CAL_RBV", asynParamInt32, &pCalRbv_, 0},
        {"CHARGES", asynParamFloat64Array, &pCharges_, 0},
        {"RAW_MON", asynParamFloat64Array, &pRawMon_, 0},
        {"RAW_CAL", asynParamFloat64Array, &pRawCal_, 0},
        {"EVENTS_E", asynParamFloat64Array, &pEvents_[0], 0},
        {"EVENTS_P", asynParamFloat64Array, &pEvents_[1], 0},
        {"BY_STATE_E", asynParamFloat64Array, &pByState_[0], 0},
        {"BY_STATE_P", asynParamFloat64Array, &pByState_[1], 0},
        {"SUM_E", asynParamFloat64Array, &pSum_[0], 0},
        {"SUM_P", asynParamFloat64Array, &pSum_[1], 0},
        {"HISTORY_E", asynParamFloat64Array, &pHistory_[0], 0},
        {"HISTORY_P", asynParamFloat64Array, &pHistory_[1], 0},
    };
    for (size_t i = 0; i < sizeof params / sizeof params[0]; i++) {
        createParam(params[i].name, params[i].type, params[i].index);
        for (int m = 0; m < kMonitors; m++)
            if (params[i].type == asynParamInt32)
                setIntegerParam(m, *params[i].index, params[i].value);
            else if (params[i].type == asynParamFloat64)
                setDoubleParam(m, *params[i].index, params[i].value);
    }
    createParam("MESSAGE", asynParamOctet, &pMessage_);
    setStringParam(pMessage_, "starting");

    uint8_t gain = 0;
    gainToBits(kDefaultGain, &gain);
    memset(last_, 0, sizeof last_);
    for (int m = 0; m < kMonitors; m++) {
        wanted_[m] = gain;
        lines_[m] = 0;
        trim_[m] = factor_[m] = 0.0;
        calFactor_[m] = 1.0;
    }
    for (int i = 0; i < kModes; i++) {
        next_[i] = filled_[i] = overruns_[i] = mismatches_[i] = 0;
        for (int m = 0; m < kMonitors; m++) history_[i][m].assign(kHistory, 0.0);
    }
}

/* ---- asyn interface: runs in the record threads ---- */

asynStatus BcmDriver::writeInt32(asynUser *pasynUser, epicsInt32 value)
{
    int p = pasynUser->reason, m = 0;
    if (getAddress(pasynUser, &m) != asynSuccess || m < 0 || m >= kMonitors) return asynError;

    if (p == pInit_ || p == pLoad_ || p == pReset_) {
        if (value) commands_ |= p == pInit_ ? CmdInit : p == pLoad_ ? CmdLoad : CmdReset;
        return asynSuccess;
    }
    uint8_t bits = 0;
    if (p == pGain_ && !gainToBits(value, &bits)) {
        epicsSnprintf(pasynUser->errorMessage, pasynUser->errorMessageSize, "no gain of %d dB",
                      (int) value);
        return asynError;
    }
    if (p == pGain_ || p == pInvert_ || p == pCal_) {
        if (!c_.driveLines && started_) {
            epicsSnprintf(pasynUser->errorMessage, pasynUser->errorMessageSize,
                          "gain lines configured read only");
            return asynError;
        }
        if (p == pGain_) wanted_[m] = (wanted_[m] & 0xc0) | bits;
        else {
            uint8_t mask = 1 << (p == pInvert_ ? LineInvert : LineCal);
            wanted_[m] = value ? wanted_[m] | mask : wanted_[m] & ~mask;
        }
        commands_ |= CmdLines;
    } else if (p != pEnable_ && p != pForceState_ && p != pForceMode_ && p != pTswAt_ &&
               p != pCalibrate_ && p != pCalApply_ && p != pTestPattern_) {
        epicsSnprintf(pasynUser->errorMessage, pasynUser->errorMessageSize, "read only");
        return asynError;
    }
    if ((p == pForceState_ && (value < 0 || value > kStates)) ||
        (p == pForceMode_ && (value < 0 || value > kModes)))
        return asynError;
    setIntegerParam(m, p, value);
    callParamCallbacks(m);
    return asynSuccess;
}

void BcmDriver::report(FILE *fp, int details)
{
    fprintf(fp, "BCM %s%s: timing %s, ADCs %s, gain lines %s%s, calibration %s, %d events\n",
            portName, c_.sim ? " (SIMULATED)" : "", tswOnline_ ? "ok" : "OFF LINE",
            adcOnline_ ? "ok" : "OFF LINE", carrierOnline_ ? "ok" : "OFF LINE",
            c_.driveLines ? "" : " (read only)", calibrated_ ? "loaded" : "NOT LOADED", updates_);
    for (int m = 0; m < kMonitors; m++)
        fprintf(fp, "  %d %s: lines 0x%02x (wanted 0x%02x), %g V/nC, trim %g nC\n", m,
                kMonitorName[m], lines_[m], wanted_[m], factor_[m], trim_[m]);
    asynPortDriver::report(fp, details);
}

/* ---- acquisition thread, with the port locked ---- */

void BcmDriver::message(const std::string &text, bool error)
{
    char last[256] = "";
    getStringParam(pMessage_, sizeof last, last);
    if (text == last) return;                   /* a retry that failed again */
    setStringParam(pMessage_, text.c_str());
    setIntegerParam(pError_, error ? 1 : 0);
    callParamCallbacks();
    errlogPrintf("%s: %s\n", portName, text.c_str());
}

void BcmDriver::publish(int parameter, const double *values, int n, int addr)
{
    doCallbacksFloat64Array(const_cast<double *>(values), n, parameter, addr);
}

void BcmDriver::loadCalibration()
{
    static const char *const name[3] = {"WCMCalBergoz", "WCMCalToroids", "WCMTrimFactors"};
    std::string text[3], error;
    GainTable bergoz, toroids;
    double trim[kMonitors];
    int i;
    unlock();                                   /* NFS: must not block the records */
    for (i = 0; i < 3; i++)
        if (!readFile(c_.directory + "/" + name[i], &text[i], &error)) break;
    lock();
    if (i == 3) {
        i = !parseGainTable(text[0], &bergoz, &error) ? 0
            : !parseGainTable(text[1], &toroids, &error) ? 1
            : !parseTrim(text[2], trim, &error) ? 2 : 3;
    }
    if (i < 3) {
        message(std::string("calibration not loaded, ") + name[i] + ": " + error, true);
        return;
    }
    bergoz_ = bergoz;
    toroids_ = toroids;
    memcpy(trim_, trim, sizeof trim_);
    calibrated_ = true;
    setIntegerParam(pCalLoaded_, 1);
    updateFactors();
    message("calibration loaded from " + c_.directory);
}

/* V/nC at the gain that the lines really have, if it can be read */
void BcmDriver::updateFactors()
{
    int paused = 0;
    for (int m = 0; m < kMonitors; m++) {
        double b[kMonitors], t[kMonitors];
        uint8_t lines = carrierOnline_ ? lines_[m] : wanted_[m];
        int dB = bitsToGain(lines);
        factor_[m] = calibrated_ && dB >= 0 && bergoz_.find(dB, b) && toroids_.find(dB, t)
                         ? b[m] * t[m] : 0.0;
        if (lines >> LineCal & 1) paused = 1;
        setDoubleParam(m, pFactor_, factor_[m]);
        setDoubleParam(m, pTrim_, trim_[m]);
        setIntegerParam(m, pGainRbv_, carrierOnline_ ? dB : -1);
        setIntegerParam(m, pInvertRbv_, lines_[m] >> LineInvert & 1);
        setIntegerParam(m, pCalRbv_, lines_[m] >> LineCal & 1);
    }
    /* as DEVIL613: no sums while a monitor is in calibration */
    setIntegerParam(pSumsPaused_, paused);
    for (int m = 0; m < kMonitors; m++) callParamCallbacks(m);
}

void BcmDriver::initAdc()
{
    std::string error;
    adcOnline_ = cal_.init(c_.range10V, &error) && mon_.init(c_.range10V, &error);
    pairing_.restart();
    setIntegerParam(pAdcOnline_, adcOnline_);
    if (adcOnline_) message("ADCs initialized");
    else if (error != adcError_) message("ADCs: " + error, true);
    adcError_ = adcOnline_ ? "" : error;
}

void BcmDriver::initCarrier()
{
    std::string error = "no answer";
    bool ok = false, before = carrierOnline_;
    for (int i = 0; i < kSetups && !ok; i++)
        ok = (!c_.driveLines || carrier_.init(wanted_, &error)) && carrier_.read(lines_);
    carrierOnline_ = ok;
    setIntegerParam(pCarrierOnline_, ok);
    updateFactors();
    if (!ok && error != linesError_) message("gain lines: " + error, true);
    else if (ok && !before) message(c_.driveLines ? "gain lines set" : "gain lines on line");
    linesError_ = ok ? "" : error;
}

/* once per second: the crate may have been switched off and on */
void BcmDriver::checkCarrier()
{
    uint8_t now[kMonitors];
    if (!carrierOnline_) return;
    /* one wrong reading must not reset the lines: read again before acting */
    bool answer = carrier_.read(now);
    if (!answer || memcmp(now, lines_, sizeof now) != 0) answer = carrier_.read(now);
    if (!answer) {
        carrierOnline_ = false;
        setIntegerParam(pCarrierOnline_, 0);
        updateFactors();
        message("gain lines: bus error", true);
    } else if (c_.driveLines && memcmp(now, wanted_, sizeof now) != 0) {
        message("gain lines changed on the board: set again", true);
        initCarrier();
    } else if (memcmp(now, lines_, sizeof now) != 0) {
        memcpy(lines_, now, sizeof now);
        updateFactors();
    }
}

void BcmDriver::execute(unsigned commands)
{
    if (commands & CmdInit) {                   /* as exeINIT(BCM).vi, and the ADCs */
        for (int m = 0; m < kMonitors && c_.driveLines; m++) {
            wanted_[m] &= 0x3f;
            setIntegerParam(m, pInvert_, 0);
            setIntegerParam(m, pCal_, 0);
        }
        adcError_.clear();
        linesError_.clear();
        initAdc();
        initCarrier();
    } else if (commands & CmdLines && carrierOnline_) {
        if (!carrier_.write(wanted_)) {
            carrierOnline_ = false;
            setIntegerParam(pCarrierOnline_, 0);
            message("gain lines: bus error", true);
        }
        checkCarrier();
    }
    if (commands & CmdLoad) loadCalibration();
    if (commands & CmdReset) {
        totals_.clear();
        totalsChanged_ = true;
    }
}

void BcmDriver::calibrate(const double volts[kMonitors])
{
    std::string bad;
    for (int m = 0; m < kMonitors; m++) {
        double ratio = calibrationRatio(volts[m], trim_[m], factor_[m]);
        if (!(ratio > 0.0 && ratio <= 1.0)) bad += std::string(" ") + kMonitorName[m];
        if (ratio > 0.0) calFactor_[m] = ratio;         /* false for NaN */
        setDoubleParam(m, pCalFactor_, calFactor_[m]);
    }
    setIntegerParam(pCalibrate_, 0);
    if (bad.empty()) message("calibration factors measured");
    else message("calibration factors not in 0-1:" + bad, true);
}

void BcmDriver::process(uint16_t tsw, double now)
{
    int16_t mon[kAdcChannels], cal[kAdcChannels];
    double rawMon[kAdcChannels], rawCal[kAdcChannels], charge[kMonitors], calVolts[kMonitors];
    double scale = adcScale(c_.range10V);

    if (!cal_.read(cal) || !mon_.read(mon)) { adcFailed("bus error"); return; }
    if (integer(pTestPattern_))                 /* debug mode of the C program */
        for (int m = 0; m < kMonitors; m++) {
            mon[m] = 1024 + 100 * m;
            cal[m] = 512 + 100 * m;
        }

    int state = integer(pForceState_) - 1, mode = integer(pForceMode_) - 1;
    Timing t = decodeTsw(forceTsw(tsw, state, mode));
    updateTimeStamp();
    lastEvent_ = now;
    setIntegerParam(pTsw_, tsw);
    setIntegerParam(pState_, t.state + 1);
    setIntegerParam(pMode_, t.mode);

    for (int i = 0; i < kAdcChannels; i++) {
        rawMon[i] = mon[i];
        rawCal[i] = cal[i];
    }
    for (int m = 0; m < kMonitors; m++) calVolts[m] = cal[m] * scale;
    if (integer(pCalibrate_)) calibrate(calVolts);
    bool apply = integer(pCalApply_) != 0;
    for (int m = 0; m < kMonitors; m++) {
        double volts = mon[m] * scale * (apply ? calFactor_[m] : 1.0);
        charge[m] = toCharge(volts, factor_[m]);
        setDoubleParam(m, pVolts_, mon[m] * scale);
        setDoubleParam(m, pCalVolts_, calVolts[m]);
    }
    publish(pRawMon_, rawMon, kAdcChannels);
    publish(pRawCal_, rawCal, kAdcChannels);

    if (t.state < 0) {                          /* no beam: not a charge */
        setIntegerParam(pNoBeam_, ++noBeam_);
    } else {
        unsigned path = integer(pSumsPaused_) ? 0 : monitorsOnPath(t.state, t.mode);
        setIntegerParam(pUpdates_, ++updates_);
        totals_.events[t.mode][t.state]++;
        for (int m = 0; m < kMonitors; m++) {
            double byState[kStates];
            setDoubleParam(m, pCharge_, charge[m]);
            last_[t.mode][t.state][m] = charge[m];
            for (int s = 0; s < kStates; s++) byState[s] = last_[t.mode][s][m];
            publish(pByState_[t.mode], byState, kStates, m);
            history_[t.mode][m][next_[t.mode]] = charge[m];
            if (path >> m & 1 && charge[m] == charge[m])    /* not NaN */
                totals_.charge[t.mode][t.state][m] += charge[m];
        }
        next_[t.mode] = (next_[t.mode] + 1) % kHistory;
        if (filled_[t.mode] < kHistory) filled_[t.mode]++;
        historyChanged_ = totalsChanged_ = true;
        publish(pCharges_, charge, kMonitors);
    }
    for (int m = 0; m < kMonitors; m++) callParamCallbacks(m);
}

void BcmDriver::adcFailed(const char *why)
{
    adcOnline_ = false;
    setIntegerParam(pAdcOnline_, 0);
    message(std::string("ADCs: ") + why, true);
}

/* the event is lost: count it and put the ADCs back to tracking */
void BcmDriver::discard(int *counters, const int *parameters, int i)
{
    setIntegerParam(parameters[i], ++counters[i]);
    if (!cal_.reset() || !mon_.reset()) adcFailed("bus error");
    callParamCallbacks();
}

void BcmDriver::poll(double now)
{
    uint16_t tsw = 0;
    bool answer = c_.tsw->read16(0, &tsw);
    if (answer != tswOnline_) {
        tswOnline_ = answer;
        setIntegerParam(pTswOnline_, answer);
        message(answer ? "timing word on line" : "timing word: no answer", !answer);
    }
    if (!adcOnline_ || !answer) return;

    /* the word is read before the status: see EventPairing */
    HiAdc::Status cal = cal_.poll(), mon = mon_.poll();
    EventPairing::Action action = pairing_.poll(tsw, cal, mon, now);
    int mode = decodeTsw(tsw).mode;
    switch (action) {
    case EventPairing::None:
        break;
    case EventPairing::Event:
        process(integer(pTswAt_) ? pairing_.at() : pairing_.before(), now);
        break;
    case EventPairing::ResetCal:                /* strobes of two different cycles */
    case EventPairing::ResetMon:
        setIntegerParam(pMismatches_[mode], ++mismatches_[mode]);
        if (!(action == EventPairing::ResetCal ? cal_ : mon_).reset()) adcFailed("bus error");
        callParamCallbacks();
        break;
    case EventPairing::Overrun:
        discard(overruns_, pOverruns_, mode);
        break;
    case EventPairing::TimedOut:
        discard(&timeouts_, &pTimeouts_, 0);
        break;
    case EventPairing::Skip:
        if (!cal_.reset() || !mon_.reset()) adcFailed("bus error");
        break;
    case EventPairing::BusError:
        adcFailed("bus error");
        break;
    }
}

void BcmDriver::publishTotals()
{
    for (int i = 0; i < kModes; i++) {
        double events[kStates];
        for (int s = 0; s < kStates; s++) events[s] = totals_.events[i][s];
        publish(pEvents_[i], events, kStates);
        for (int m = 0; m < kMonitors; m++) {
            double sum[kStates];
            for (int s = 0; s < kStates; s++) sum[s] = totals_.charge[i][s][m];
            publish(pSum_[i], sum, kStates, m);
        }
    }
    totalsChanged_ = false;
}

/* oldest first */
void BcmDriver::publishHistory()
{
    std::vector<double> ordered;
    for (int i = 0; i < kModes; i++) {
        if (!filled_[i]) continue;
        for (int m = 0; m < kMonitors; m++) {
            const std::vector<double> &h = history_[i][m];
            ordered.clear();
            if (filled_[i] == kHistory) ordered.assign(h.begin() + next_[i], h.end());
            ordered.insert(ordered.end(), h.begin(), h.begin() + next_[i]);
            publish(pHistory_[i], &ordered[0], (int) ordered.size(), m);
        }
    }
    historyChanged_ = false;
}

void BcmDriver::housekeeping(double now)
{
    double elapsed = now - lastHousekeeping_;
    if (elapsed < 1.0) return;
    NtpClockStatus clock;
    ntpClockStatus(&clock);
    setIntegerParam(pClockSync_, clock.synchronized);
    setDoubleParam(pClockError_, clock.error * 1e3);
    setDoubleParam(pClockFast_, (1.0 / clock.rate - 1.0) * 100.0);
    setDoubleParam(pClockAge_, clock.age);
    /* seconds of the counter -> true ones */
    setDoubleParam(pRate_, (updates_ - lastUpdates_) / (elapsed * clock.rate));
    setDoubleParam(pAge_, (now - (lastEvent_ < 0.0 ? start_ : lastEvent_)) * clock.rate);
    lastUpdates_ = updates_;
    lastHousekeeping_ = now;
    updateTimeStamp();
    if (totalsChanged_) publishTotals();
    if (historyChanged_) publishHistory();
    checkCarrier();
    setIntegerParam(pRereads_, carrier_.rereads);
    setIntegerParam(pLatePolls_, latePolls_);
    if (now - lastRetry_ >= kRetryPeriod) {
        lastRetry_ = now;
        if (!adcOnline_) initAdc();
        if (!carrierOnline_) initCarrier();
    }
    callParamCallbacks();
}

/* 10 Hz, all states in turn, electrons and positrons. As on dante064 the word of an
 * event changes just before its strobes, and the beam follows the word before. */
void BcmDriver::simulate(double now)
{
    static const uint16_t word[] = {0x0004, 0x0008, 0x0010, 0x0100, 0x0044, 0x0048, 0x0050, 0x0240};
    if (!c_.sim || now < nextShot_) return;
    if (shots_ % 2 == 0) {
        nextShot_ = now + 0.005;                /* of the signal strobe */
        uint8_t lines[kMonitors];               /* as driven, not as wanted */
        for (int m = 0; m < kMonitors; m++) {
            lines[m] = 0;
            for (int l = 0; l < kLines; l++) {
                LinePosition p = linePosition(m, l);
                lines[m] |= (c_.sim->carrier.port(p.port) >> p.bit & 1) << l;
            }
        }
        c_.sim->beam.shoot(c_.sim->tsw.word, lines, simMon_, simCal_);
        c_.sim->tsw.word = word[shots_ / 2 % 8];
        c_.sim->adc.strobe(c_.calModule, simCal_);
        simNext_ = now - simNext_ > 0.2 ? now + 0.1 : simNext_ + 0.1;
    } else {
        c_.sim->adc.strobe(c_.monModule, simMon_);
        nextShot_ = simNext_;
    }
    shots_++;
}

/* Until the tick. epicsThreadSleep(0.01) compares the time of the counter: when this is
 * not faster than the tick it lasts two ticks, and strobes of two cycles look like one. */
static void waitTicks(double seconds)
{
#ifdef __rtems__
    double ticks = floor(seconds * rtems_clock_get_ticks_per_second() + 0.5);
    rtems_task_wake_after(ticks > 1.0 ? (rtems_interval) ticks : 1);
#else
    epicsThreadSleep(seconds);
#endif
}

void BcmDriver::run()
{
    lock();
    started_ = true;
    start_ = lastHousekeeping_ = lastRetry_ = epicsMonotonicGet() * 1e-9;
    lastLoop_ = start_ + 1.0;                   /* the set up is slow */
    loadCalibration();
    poll(start_);                               /* only the timing word: no ADC yet */
    if (!tswOnline_) message("timing word: no answer", true);
    initAdc();
    initCarrier();                              /* last: errors stay in Message */
    for (;;) {
        unlock();
        waitTicks(c_.pollPeriod);
        lock();
        double now = epicsMonotonicGet() * 1e-9;
        if (now - lastLoop_ > c_.pollPeriod + kLatePoll - 0.01) latePolls_++;
        lastLoop_ = now;
        unsigned commands = commands_;
        commands_ = 0;
        if (commands) execute(commands);
        simulate(now);
        if (integer(pEnable_)) {
            poll(now);
        } else if (adcOnline_) {                /* no old events when it restarts */
            if (!cal_.reset() || !mon_.reset()) adcFailed("bus error");
            pairing_.restart();
        }
        housekeeping(now);
    }
}

/* Diagnostics: when does the timing word change with respect to the strobe? Reads
 * both without pauses and prints the changes. Meanwhile there is no acquisition:
 * the strobes are only seen, and each time the ADCs go back to tracking. */
void BcmDriver::trace(int ms)
{
    struct Change { double t; uint16_t tsw; int cal, mon; };
    static const char *const names[] = {"waiting", "partial", "STROBE", "OVERRUN", "BUS ERROR"};
    const size_t limit = 4000;
    std::vector<Change> changes;
    changes.reserve(limit);
    unsigned reads = 0;
    double longest = 0.0;
    epicsThreadId self = epicsThreadGetIdSelf();
    unsigned priority = epicsThreadGetPriority(self);

    lock();
    if (!adcOnline_ || !tswOnline_) {
        unlock();
        printf("%s: timing word or ADCs off line\n", portName);
        return;
    }
    epicsThreadSetPriority(self, epicsThreadPriorityHigh);
    bool ok = cal_.reset() && mon_.reset();
    double start = epicsMonotonicGet() * 1e-9, now = start, previous = start;
    Change last = {0.0, 0, -1, -1};
    while (ok && now - start < ms * 1e-3 && changes.size() < limit) {
        Change c;
        simulate(now);
        ok = c_.tsw->read16(0, &c.tsw);
        c.cal = cal_.poll();
        c.mon = mon_.poll();
        now = epicsMonotonicGet() * 1e-9;
        c.t = now - start;
        if (now - previous > longest) longest = now - previous;
        previous = now;
        reads++;
        if (c.cal == HiAdc::BusError || c.mon == HiAdc::BusError) ok = false;
        if (c.tsw != last.tsw || c.cal != last.cal || c.mon != last.mon) changes.push_back(c);
        last = c;
        if (c.cal >= HiAdc::Ready && c.mon >= HiAdc::Ready && !(cal_.reset() && mon_.reset()))
            ok = false;
    }
    cal_.reset();
    mon_.reset();
    pairing_.restart();
    unlock();
    epicsThreadSetPriority(self, priority);

    printf("# %s: %u readings in %.1f ms, longest pause %.0f us%s\n", portName, reads,
           (now - start) * 1e3, longest * 1e6, ok ? "" : ", stopped by a BUS ERROR");
    printf("# ms word calibration-ADC signal-ADC\n");
    for (size_t i = 0; i < changes.size(); i++)
        printf("%.3f 0x%04x %s %s\n", changes[i].t * 1e3, changes[i].tsw, names[changes[i].cal],
               names[changes[i].mon]);
    printf("# end\n");
}

/* ---- iocsh ---- */

static std::vector<BcmDriver *> ports;

#ifdef BCM_VME
static BusIo *window(const char *port, const char *what, epicsUInt32 address, size_t size)
{
    volatile void *base;
    std::string name = std::string(port) + " " + what;
    /* devLib keeps the pointer to the name */
    if (devRegisterAddress(epicsStrDup(name.c_str()), atVMEA16, address, size, &base) == 0)
        return new VmeWindow(base);
    errlogPrintf("%s: can't map VME A16 0x%04x\n", name.c_str(), (unsigned) address);
    return new NoWindow;
}
#endif

static const iocshArg cfgPort = {"port", iocshArgString};
static const iocshArg cfgMode = {"VME or SIM", iocshArgString};
static const iocshArg cfgTsw = {"A16 address of the timing word", iocshArgInt};
static const iocshArg cfgAdc = {"A16 address of the HiADC carrier", iocshArgInt};
static const iocshArg cfgMon = {"HiADC module of the signals, 0-3", iocshArgInt};
static const iocshArg cfgCal = {"HiADC module of the calibration, 0-3", iocshArgInt};
static const iocshArg cfgRange = {"ADC range, 5 or 10 V", iocshArgInt};
static const iocshArg cfgCarrier = {"A16 address of the VMIO12 of the gain lines", iocshArgInt};
static const iocshArg cfgDrive = {"1: drive the gain lines, 0: only read them", iocshArgInt};
static const iocshArg cfgDir = {"directory of the calibration files", iocshArgString};
static const iocshArg cfgPeriod = {"poll period [ms], default 10", iocshArgInt};
static const iocshArg *const cfgArgs[] = {&cfgPort, &cfgMode, &cfgTsw, &cfgAdc, &cfgMon, &cfgCal,
                                          &cfgRange, &cfgCarrier, &cfgDrive, &cfgDir, &cfgPeriod};
static const iocshFuncDef cfgDef = {"BcmConfigure", 11, cfgArgs};

static void cfgCall(const iocshArgBuf *args)
{
    const char *port = args[0].sval, *mode = args[1].sval;
    bool sim = mode && strcmp(mode, "SIM") == 0;
    int limit = sim ? 1 : 3, mon = args[4].ival, cal = args[5].ival, range = args[6].ival;
    if (!port || !*port || !mode || (!sim && strcmp(mode, "VME") != 0) || !args[9].sval ||
        mon < 0 || mon > limit || cal < 0 || cal > limit || mon == cal ||
        (range != 5 && range != 10)) {
        errlogPrintf("BcmConfigure port VME|SIM tsw adc mon cal 5|10 carrier drive dir [ms]: "
                     "bad arguments\n");
        iocshSetError(-1);
        return;
    }
    Config c;
    c.sim = NULL;
    if (sim) {
        c.sim = new Simulation;
        c.sim->tsw.word = 0x0240;
        c.tsw = &c.sim->tsw;
        c.adc = &c.sim->adc;
        c.carrier = &c.sim->carrier;
        c.sim->adc.present = args[3].ival != 0;         /* address 0: a missing board */
        c.sim->carrier.present = args[7].ival != 0;
        errlogPrintf("%s: SIMULATED beam charge monitors, not the real ones\n", port);
    } else {
#ifdef BCM_VME
        c.tsw = window(port, "TSW", args[2].ival, 2);
        c.adc = window(port, "HiADC", args[3].ival, 0x400);
        c.carrier = window(port, "gain", args[7].ival, 0x100);
#else
        errlogPrintf("%s: no VME on this target, only SIM\n", port);
        c.tsw = c.adc = c.carrier = new NoWindow;
#endif
    }
    c.monModule = mon;
    c.calModule = cal;
    c.range10V = range == 10;
    c.driveLines = args[8].ival != 0;
    c.directory = args[9].sval;
    c.pollPeriod = (args[10].ival > 0 ? args[10].ival : 10) * 1e-3;
    ports.push_back(new BcmDriver(port, c));
}

static const iocshArg traceMs = {"duration [ms], 1-1000", iocshArgInt};
static const iocshArg *const traceArgs[] = {&cfgPort, &traceMs};
static const iocshFuncDef traceDef = {"BcmTrace", 2, traceArgs};

static void traceCall(const iocshArgBuf *args)
{
    int ms = args[1].ival;
    for (size_t i = 0; args[0].sval && ms > 0 && ms <= 1000 && i < ports.size(); i++)
        if (strcmp(ports[i]->portName, args[0].sval) == 0) {
            ports[i]->trace(ms);
            return;
        }
    printf("BcmTrace port ms: unknown port or not 1-1000 ms\n");
}

/* after iocInit: the records are there for the callbacks */
static void startThreads(initHookState state)
{
    if (state != initHookAfterIocRunning) return;
    for (size_t i = 0; i < ports.size(); i++)
        epicsThreadCreate(ports[i]->portName, epicsThreadPriorityHigh,
                          epicsThreadGetStackSize(epicsThreadStackBig), runC, ports[i]);
}

static void bcmRegister(void)
{
    static bool done = false;
    if (done) return;
    done = true;
    iocshRegister(&cfgDef, cfgCall);
    iocshRegister(&traceDef, traceCall);
    initHookRegister(startThreads);
}
extern "C" {
epicsExportRegistrar(bcmRegister);
}
