// Sound-seeking spider with a front mic and a back mic.
//
// How it finds direction:
//   Both mics are sampled at the same moment during one sound event. The balance
//       d = (front - back) / (front + back)
//   is +1 when the sound is straight ahead, 0 when it is to the side and -1 when it
//   is straight behind. That gives the ANGLE away from the nose (0..180 degrees) from
//   a single sound.
//
//   Two mics on one front/back line cannot tell LEFT from RIGHT (a sound 60 deg to
//   the left and one 60 deg to the right give the same d). So the spider guesses a
//   side, turns, and checks the next sound: if the angle got smaller the guess was
//   right, and if it got bigger it flips side. That costs at most one wrong turn.
//
// Usage:
//   sudo ./spider        run the robot (Ctrl+C to stop)
//   sudo ./spider test   stand still and print the mic readings (use this to tune)
//
// Build together with your Spider/SpiderLeg/ServoMotor/MMap files.

#include "Spider.cpp"
#include "Adc.h"
#include <vector>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <unistd.h>
#include <sys/time.h>
#include <iostream>
using namespace std;

// ---- Settings you may need to tune --------------------------------------
static const int          MIC_FRONT        = 1;      // ADC channel of the front mic's ENVELOPE
static const int          MIC_BACK         = 2;      // ADC channel of the back mic's ENVELOPE
static const int          TURNS_PER_CIRCLE = 8;      // ~45 deg per turn step (measure yours)
static const int          WALK_STEPS       = 3;      // forward steps once facing the sound
static const unsigned int SETTLE_US        = 300000; // let servo noise die down before listening
static const unsigned int EVENT_MS         = 50;     // minimum time to track peaks after a sound starts
static const unsigned int EVENT_MAX_MS     = 500;    // maximum time (for long, continuous sounds)
static const int          MARGIN           = 60;     // above room noise = sound starts (your ON level)
static const int          OFF_MARGIN       = 20;     // below this = sound has ended (your OFF level)

// Back mic gain correction. Two mic modules are never equally sensitive.
// In test mode, make a sound exactly to the SIDE of the spider and copy the
// "suggested BACK_GAIN" it prints.
static const double       BACK_GAIN        = 1.0;

// Largest balance you actually get with the sound straight ahead. Real mics
// never reach a perfect +1. In test mode, make a sound straight in FRONT and copy
// the "d" value it prints (something like 0.4 to 0.8).
static const double       D_FRONT          = 0.6;

// -------------------------------------------------------------------------

static const double STEP_DEG = 360.0 / TURNS_PER_CIRCLE;

static long nowMs()
{
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return tv.tv_sec * 1000L + tv.tv_usec / 1000;
}

// Room-noise level of each mic: 90th percentile of 3 seconds of readings
static void calibrate(AdcReader &adc, unsigned int &ambFront, unsigned int &ambBack)
{
    vector<unsigned int> f, b;
    for (int i = 0; i < 300; ++i)
    {
        f.push_back(adc.read(MIC_FRONT));
        b.push_back(adc.read(MIC_BACK));
        usleep(10000);
    }
    sort(f.begin(), f.end());
    sort(b.begin(), b.end());
    ambFront = f[(f.size() * 9) / 10];
    ambBack  = b[(b.size() * 9) / 10];
}

// Wait (servos still) until either mic goes above room noise, then record the
// peak of BOTH mics over the same window. This way they hear the same sound.
// Returns the energy above ambient for each mic.
static void waitForSound(AdcReader &adc, unsigned int ambF, unsigned int ambB,
                         double &ef, double &eb)
{
    usleep(SETTLE_US);
    while (true)
    {
        unsigned int f = adc.read(MIC_FRONT);
        unsigned int b = adc.read(MIC_BACK);
        if ((int)f - (int)ambF > MARGIN || (int)b - (int)ambB > MARGIN)
            break;
        usleep(1000);
    }

    // Track both peaks until BOTH mics drop back below the OFF level
    // (hysteresis, like your mic test), with EVENT_MS as a minimum and
    // EVENT_MAX_MS as a cap so a continuous sound still gets measured.
    unsigned int pf = 0, pb = 0;
    long start = nowMs();
    while (true)
    {
        unsigned int f = adc.read(MIC_FRONT);
        unsigned int b = adc.read(MIC_BACK);
        if (f > pf) pf = f;
        if (b > pb) pb = b;

        long elapsed = nowMs() - start;
        bool quiet = (int)f - (int)ambF < OFF_MARGIN && (int)b - (int)ambB < OFF_MARGIN;
        if (elapsed >= (long)EVENT_MAX_MS) break;
        if (elapsed >= (long)EVENT_MS && quiet) break;
        usleep(1000);
    }

    ef = max(0.0, (double)pf - ambF);
    eb = max(0.0, ((double)pb - ambB) * BACK_GAIN);

    // Let the tail of the sound (echoes, envelope decay) pass so it is not
    // counted as a second event.
    usleep(300000);
}

// Balance in [-1, 1]: +1 front, 0 side, -1 back
static double balance(double ef, double eb)
{
    if (ef + eb < 1.0) return 0.0;
    return (ef - eb) / (ef + eb);
}

// Angle of the sound away from the nose, 0..180 degrees
static double angleFromNose(double d)
{
    double dn = d / D_FRONT;
    if (dn > 1.0)  dn = 1.0;
    if (dn < -1.0) dn = -1.0;
    return acos(dn) * 180.0 / M_PI;
}

// Positive = counter-clockwise, negative = clockwise
static void turnSteps(Spider &spider, int n)
{
    if (n > 0)
    {
        for (int i = 0; i < n; ++i) spider.TurnCounterClockWise();
    }
    else if (n < 0)
    {
        for (int i = 0; i < -n; ++i) spider.TurnClockWise();
    }
}

// Print readings for tuning BACK_GAIN and D_FRONT. The spider does not move.
static void testMode(AdcReader &adc, unsigned int ambF, unsigned int ambB)
{
    cout << "TEST MODE: make sounds from the front, the side and the back.\n"
         << "  front: copy the 'd' value into D_FRONT\n"
         << "  side:  copy the suggested BACK_GAIN\n" << endl;
    while (true)
    {
        double ef, eb;
        waitForSound(adc, ambF, ambB, ef, eb);
        double d = balance(ef, eb);
        double rawBack = (BACK_GAIN > 0) ? eb / BACK_GAIN : eb;
        cout << "front " << (int)ef << "  back " << (int)rawBack
             << "  d = " << d
             << "  angle ~ " << (int)angleFromNose(d) << " deg";
        if (rawBack > 0)
            cout << "  (suggested BACK_GAIN if this was from the side: " << ef / rawBack << ")";
        cout << endl;
    }
}

int main(int argc, char **argv)
{
    bool test = (argc > 1 && strcmp(argv[1], "test") == 0);

    AdcReader adc;
    Spider Spider;
    if (!test)
    {
        cout << "Spider Init" << endl;
        Spider.Init();
        cout << "Spider Standup" << endl;
        Spider.Standup();
    }

    cout << "Calibrating (keep normal background noise, no claps)..." << endl;
    unsigned int ambF, ambB;
    calibrate(adc, ambF, ambB);
    cout << "ambient front = " << ambF << "  back = " << ambB << endl;

    if (test)
    {
        // Show all 8 channels so you can see which pin each mic is really on.
        // Clap or talk near one mic at a time and watch which column jumps.
        cout << "\nAll ADC channels (CH0..CH7), 5 seconds:" << endl;
        for (int n = 0; n < 25; ++n)
        {
            for (unsigned int ch = 0; ch < 8; ++ch)
                cout << "CH" << ch << "=" << adc.read(ch) << "\t";
            cout << endl;
            usleep(200000);
        }
        cout << endl;
        testMode(adc, ambF, ambB);
    }

    int    side       = +1;     // which way we guess the sound is: +1 = left (CCW), -1 = right (CW)
    bool   justTurned = false;
    double prevAngle  = 0.0;

    while (true)
    {
        double ef, eb;
        waitForSound(adc, ambF, ambB, ef, eb);
        double d     = balance(ef, eb);
        double angle = angleFromNose(d);
        int    steps = (int)lround(angle / STEP_DEG);

        cout << "front " << (int)ef << "  back " << (int)eb
             << "  d = " << d << "  ~" << (int)angle << " deg from nose";

        // After a turn, the angle should have shrunk. If it grew by more than
        // half a step, the sound was on the other side, so flip the guess.
        if (justTurned && angle > prevAngle + STEP_DEG / 2)
        {
            side = -side;
            cout << "  (wrong side, flipping)";
        }

        if (steps == 0)
        {
            cout << "  -> facing it, walking" << endl;
            for (int i = 0; i < WALK_STEPS; ++i)
                Spider.MoveForward();
            justTurned = false;
        }
        else
        {
            cout << "  -> turning " << steps << (side > 0 ? " left" : " right") << endl;
            turnSteps(Spider, side * steps);
            justTurned = true;
        }
        prevAngle = angle;
    }
    return 0;
}