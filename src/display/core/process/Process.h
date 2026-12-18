#ifndef PROCESS_H
#define PROCESS_H

constexpr double PREDICTIVE_TIME = 4000.0;                // post-stop settle window and delay sanity cap (ms)
constexpr double BREW_PREDICTIVE_RATE_WINDOW_MS = 1250.0; // responsive brew flow-rate regression window (ms)

class Process {
  public:
    Process() = default;
    virtual ~Process() = default;

    virtual bool isRelayActive() = 0;

    virtual bool isAltRelayActive() = 0;

    virtual float getPumpValue() = 0;

    virtual void progress() = 0;

    virtual bool isActive() = 0;

    virtual bool isComplete() = 0;

    virtual int getType() = 0;

    // Utility cycles (e.g. a brew-head flush) are MODE_BREW mechanically but are
    // not real shots: they must be excluded from shot history, EspressoRL/autotune
    // capture, and post-shot feedback prompts. Overridden by utility-capable processes.
    virtual bool isUtility() const { return false; }

    virtual void updateVolume(double volume) = 0;
};

enum class ProcessTarget { VOLUMETRIC, TIME };
enum class ProcessPhase { RUNNING, FINISHED, INTERRUPTED };

#endif // PROCESS_H
