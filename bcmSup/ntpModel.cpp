#include <math.h>
#include "ntpClock.h"

static const double kStep = 0.2;                /* s, more is not a normal error */
static const double kSpread = 0.02;             /* s, between two that confirm each other */
static const double kWrongRate = 0.05;           /* largest error of the rate */
static const double kMaxSlew = 0.005;           /* s per s */
static const int64_t kBaseline = 1800 * 1000000000LL;   /* measure of the rate, at least */
static const int64_t kShortest = 4 * 1000000000LL;

ClockModel::ClockModel(double rate)
    : valid_(false), suspect_(false), refCounter_(0), refTime_(0), rate_(rate), slew_(0.0),
      error_(0.0), suspectCounter_(0), suspectTime_(0), slewEnd_(0), oldCounter_(0), oldTime_(0), newCounter_(0),
      newTime_(0)
{
}

int64_t ClockModel::now(int64_t counter) const
{
    int64_t slewed = counter < slewEnd_ ? counter : slewEnd_;
    double extra = slewed > refCounter_ ? (double) (slewed - refCounter_) * slew_ : 0.0;
    /* rate - 1, small: no loss of digits after days */
    return refTime_ + (counter - refCounter_) +
           (int64_t) ((double) (counter - refCounter_) * (rate_ - 1.0) + extra);
}

void ClockModel::anchor(int64_t counter, int64_t time)
{
    refCounter_ = oldCounter_ = newCounter_ = slewEnd_ = counter;
    refTime_ = oldTime_ = newTime_ = time;
    slew_ = 0.0;
    suspect_ = false;
}

ClockModel::Result ClockModel::sync(int64_t counter, int64_t time)
{
    if (!valid_) {
        anchor(counter, time);
        valid_ = true;
        return First;
    }
    int64_t mine = now(counter);
    error_ = (double) (time - mine) * 1e-9;
    if (fabs(error_) > kStep) {
        /* two such answers confirm each other when the time between them is right,
         * also with a wrong rate */
        double elapsed = (double) (counter - suspectCounter_), passed = (double) (time - suspectTime_);
        if (!suspect_ || fabs(passed - elapsed * rate_) > kSpread * 1e9 + kWrongRate * elapsed) {
            suspect_ = true;
            suspectCounter_ = counter;
            suspectTime_ = time;
            return Suspect;
        }
        if (elapsed >= kShortest) rate_ = passed / elapsed;
        anchor(counter, time);
        return Stepped;
    }
    suspect_ = false;
    int64_t interval = counter - refCounter_;
    if (counter - oldCounter_ >= kShortest)
        rate_ = (double) (time - oldTime_) / (double) (counter - oldCounter_);
    if (counter - newCounter_ >= kBaseline) {
        oldCounter_ = newCounter_;
        oldTime_ = newTime_;
        newCounter_ = counter;
        newTime_ = time;
    }
    /* the error goes away during the next interval, without jumps */
    refCounter_ = counter;
    refTime_ = mine;
    slew_ = interval > 0 ? error_ * 1e9 / (double) interval : 0.0;
    if (slew_ > kMaxSlew) slew_ = kMaxSlew;
    if (slew_ < -kMaxSlew) slew_ = -kMaxSlew;
    slewEnd_ = slew_ != 0.0 ? counter + (int64_t) (error_ * 1e9 / slew_) : counter;
    return Slewed;
}
