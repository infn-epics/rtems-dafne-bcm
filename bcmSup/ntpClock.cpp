/* NTP client and EPICS time provider around ClockModel */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <string>
#include <vector>

#include <epicsExport.h>
#include <epicsMutex.h>
#include <epicsStdio.h>
#include <epicsThread.h>
#include <epicsTime.h>
#include <errlog.h>
#include <generalTimeSup.h>
#include <iocsh.h>
#include <osiSock.h>
#ifdef __rtems__
#include <rtems.h>
#include <sys/time.h>
#endif

#include "ntpClock.h"

namespace {

const double kTimeout = 1.0;                    /* s, answer of a server */
const int64_t kMaxTrip = 100000000;             /* ns, longer answers are not used */
const int64_t kUnixToNtp = 2208988800LL, kUnixToEpics = POSIX_TIME_AT_EPICS_EPOCH;
const unsigned kFailures = 5;
const int64_t kSecond = 1000000000LL;

struct Server { sockaddr_in address; std::string name; };

struct {
    epicsMutexId lock;
    ClockModel model;
    std::vector<Server> servers;
    double interval;
    unsigned good, failed, inARow;
    int64_t last;
    std::string server;
} clk;

int64_t counter() { return (int64_t) epicsMonotonicGet(); }

int64_t fromNtp(const unsigned char *p)         /* ns since 1970; good until 2104 */
{
    uint32_t s = (uint32_t) p[0] << 24 | p[1] << 16 | p[2] << 8 | p[3];
    uint32_t f = (uint32_t) p[4] << 24 | p[5] << 16 | p[6] << 8 | p[7];
    int64_t seconds = s;
    if (s < 0x80000000u) seconds += 0x100000000LL;      /* era 1, from 2036 */
    return (seconds - kUnixToNtp) * kSecond + (int64_t) (((uint64_t) f * 1000000000u) >> 32);
}

/* one request: the true time at a reading of the counter */
bool ask(const Server &server, int64_t *at, int64_t *time)
{
    unsigned char out[48] = {0x23}, in[128];
    int64_t sent = counter();
    memcpy(out + 40, &sent, 8);                 /* the server sends it back */
    SOCKET s = epicsSocketCreate(AF_INET, SOCK_DGRAM, 0);
    if (s == INVALID_SOCKET) return false;
    bool ok = false;
    struct timeval timeout = {(int) kTimeout, 0};
    if (setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, (char *) &timeout, sizeof timeout) == 0 &&
        connect(s, (const sockaddr *) &server.address, sizeof server.address) == 0 &&
        send(s, (const char *) out, sizeof out, 0) == (int) sizeof out) {
        int n = recv(s, (char *) in, sizeof in, 0);
        int64_t received = counter();
        /* server mode, synchronized, stratum 1-15, answer to this request */
        ok = n >= 48 && (in[0] & 7) == 4 && in[0] >> 6 != 3 && in[1] >= 1 && in[1] <= 15 &&
             memcmp(in + 24, out + 40, 8) == 0 && received - sent <= kMaxTrip;
        *at = sent + (received - sent) / 2;
        int64_t arrived = fromNtp(in + 32), left = fromNtp(in + 40);
        *time = arrived + (left - arrived) / 2;
    }
    epicsSocketDestroy(s);
    return ok;
}

int current(epicsTimeStamp *stamp)
{
    epicsMutexMustLock(clk.lock);
    bool valid = clk.model.valid();
    int64_t t = valid ? clk.model.now(counter()) : 0;
    epicsMutexUnlock(clk.lock);
    if (!valid) return S_time_unsynchronized;
    stamp->secPastEpoch = (epicsUInt32) (t / kSecond - kUnixToEpics);
    stamp->nsec = (epicsUInt32) (t % kSecond);
    return epicsTimeOK;
}

/* The tick of the i8254 is right also where the counter is not. */
double rateFromTick()
{
#ifdef __rtems__
    epicsThreadSleep(0.02);                     /* returns just after a tick */
    rtems_interval tick = rtems_clock_get_ticks_since_boot();
    int64_t start = counter();
    epicsThreadSleep(2.0);
    double ticks = rtems_clock_get_ticks_since_boot() - tick;
    double rate = ticks / rtems_clock_get_ticks_per_second() * 1e9 / (double) (counter() - start);
    if (rate > 0.8 && rate < 1.25) return rate;
#endif
    return 1.0;
}

void run(void *)
{
    clk.model.setRate(rateFromTick());
    size_t first = 0;                           /* the last that answered */
    for (unsigned n = 0;; n++) {
        bool ok = false;
        for (size_t i = 0; i < clk.servers.size() && !ok; i++) {
            const Server &server = clk.servers[(first + i) % clk.servers.size()];
            int64_t at = 0, time = 0;
            ok = ask(server, &at, &time);
            if (!ok) continue;
            first = (first + i) % clk.servers.size();
            epicsMutexMustLock(clk.lock);
            ClockModel::Result result = clk.model.sync(at, time);
            double error = clk.model.error();
            bool back = clk.inARow >= kFailures;
            clk.good++;
            clk.inARow = 0;
            clk.last = at;
            clk.server = server.name;
            epicsMutexUnlock(clk.lock);
            if (result == ClockModel::First || back)
                errlogPrintf("NTP clock: time from %s\n", server.name.c_str());
            else if (result == ClockModel::Suspect)
                errlogPrintf("NTP clock: %s is %.3f s away, not used until confirmed\n",
                             server.name.c_str(), error);
            else if (result == ClockModel::Stepped)
                errlogPrintf("NTP clock: time changed by %.3f s\n", error);
        }
        if (!ok) {
            epicsMutexMustLock(clk.lock);
            clk.failed++;
            bool lost = ++clk.inARow == kFailures;
            epicsMutexUnlock(clk.lock);
            if (lost) errlogPrintf("NTP clock: no answer, going on with the last rate\n");
        }
        epicsThreadSleep(n < 4 ? clk.interval / 4 : clk.interval);
    }
}

} /* namespace */

bool ntpClockStart(const char *servers, double interval)
{
    if (clk.lock || !servers) return false;
    std::vector<Server> list;
    std::string text = servers;
    for (size_t i = 0; (i = text.find_first_not_of(" ,", i)) != std::string::npos;) {
        size_t end = text.find_first_of(" ,", i);
        Server s;
        s.name = text.substr(i, end == std::string::npos ? end : end - i);
        if (aToIPAddr(s.name.c_str(), 123, &s.address) != 0) {
            errlogPrintf("NTP clock: bad address %s\n", s.name.c_str());
            return false;
        }
        list.push_back(s);
        i = end;
        if (end == std::string::npos) break;
    }
    if (list.empty()) return false;
    clk.servers = list;
    clk.interval = interval;
    clk.lock = epicsMutexMustCreate();
    osiSockAttach();
    generalTimeRegisterCurrentProvider("NTP clock", 50, current);
    epicsThreadCreate("ntpClock", epicsThreadPriorityHigh,
                      epicsThreadGetStackSize(epicsThreadStackMedium), run, NULL);
    return true;
}

void ntpClockStatus(NtpClockStatus *s)
{
    memset(s, 0, sizeof *s);
    s->rate = 1.0;
    if (!clk.lock) return;
    epicsMutexMustLock(clk.lock);
    s->running = true;
    s->synchronized = clk.model.valid() && clk.inARow < kFailures;
    s->rate = clk.model.rate();
    s->error = clk.model.error();
    s->age = clk.good ? (counter() - clk.last) * 1e-9 * s->rate : -1.0;
    s->good = clk.good;
    s->failed = clk.failed;
    strncpy(s->server, clk.server.c_str(), sizeof s->server - 1);
    epicsMutexUnlock(clk.lock);
}

static const iocshArg startServers = {"\"ip[:port] ...\"", iocshArgString};
static const iocshArg startInterval = {"seconds between requests, default 60", iocshArgInt};
static const iocshArg *const startArgs[] = {&startServers, &startInterval};
static const iocshFuncDef startDef = {"NtpClockStart", 2, startArgs};
static void startCall(const iocshArgBuf *args)
{
    if (!ntpClockStart(args[0].sval, args[1].ival >= 4 ? args[1].ival : 60)) {
        errlogPrintf("NtpClockStart: already started, or no valid address\n");
        iocshSetError(-1);
    }
}

static const iocshFuncDef reportDef = {"NtpClockReport", 0, NULL};
static void reportCall(const iocshArgBuf *)
{
    NtpClockStatus s;
    ntpClockStatus(&s);
    printf("NTP clock: %s, server %s, last answer %.0f s ago, %u good, %u failed\n",
           !s.running ? "not started" : s.synchronized ? "synchronized" : "NOT synchronized",
           s.server[0] ? s.server : "none", s.age, s.good, s.failed);
    printf("counter %.4f%% fast, last error %.6f s\n", (1.0 / s.rate - 1.0) * 100.0, s.error);
}

static void ntpClockRegister(void)
{
    iocshRegister(&startDef, startCall);
    iocshRegister(&reportDef, reportCall);
}
extern "C" {
epicsExportRegistrar(ntpClockRegister);
}
