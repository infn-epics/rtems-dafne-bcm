/* Time of day from NTP for a board whose clock has a wrong rate.
 *
 * On the VMIVME-7750 with RTEMS 6 the monotonic counter runs 2.7% fast, the system
 * time is set only once at boot, and NTPTime of EPICS base uses the same counter.
 * Here the counter is only a ruler: its rate is measured, first with the clock tick,
 * then with the NTP servers, and the time never jumps for a normal correction. */
#ifndef NTP_CLOCK_H
#define NTP_CLOCK_H

#include <stdint.h>

/* Arithmetic only: ns of the counter -> ns since 1970. No locks. */
class ClockModel {
public:
    enum Result { First, Slewed, Suspect, Stepped };
    explicit ClockModel(double rate = 1.0);
    bool valid() const { return valid_; }
    int64_t now(int64_t counter) const;
    /* true time at a reading of the counter. A sudden difference is used only when
     * the next one confirms it. */
    Result sync(int64_t counter, int64_t time);
    void setRate(double rate) { if (!valid_) rate_ = rate; }
    double rate() const { return rate_; }       /* true seconds per second of the counter */
    double error() const { return error_; }     /* s, found by the last sync */
private:
    void anchor(int64_t counter, int64_t time);
    bool valid_, suspect_;
    int64_t refCounter_, refTime_;
    double rate_, slew_, error_;
    int64_t suspectCounter_, suspectTime_;
    int64_t slewEnd_;                           /* counter; the slew stops there */
    int64_t oldCounter_, oldTime_, newCounter_, newTime_;       /* to measure the rate */
};

/* Starts the thread and registers the EPICS time provider. servers: "ip[:port] ..." */
bool ntpClockStart(const char *servers, double interval);

struct NtpClockStatus {
    bool running, synchronized;                 /* answer in the last five requests */
    double rate, error, age;                    /* s since the last good answer */
    unsigned good, failed;
    char server[32];
};
void ntpClockStatus(NtpClockStatus *status);

#endif
