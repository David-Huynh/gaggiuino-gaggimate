#ifndef CONTROLLER_H
#define CONTROLLER_H

#include "AutoTuning.h"
#include "BrewTareOperation.h"
#include "GaggiMateClient.h"

#include <atomic>
#include <cstdint>
#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL)
#include "LiveBrewLease.h"
#endif
#include "LiveBrewTargetUpdate.h"
#include "PluginManager.h"
#include "ScaleSourceResolver.h"
#include "Settings.h"
#include "StorageCoordinator.h"
#include "SystemInfo.h"
#include <WiFi.h>
#include <atomic>
#include <display/core/ButtonHandler.h>
#include <display/core/ProfileManager.h>
#include <display/core/WarningManager.h>
#include <display/core/process/Process.h>
#include <display/drivers/Driver.h>
#include <memory>
#include <mutex>
#include <optional>
#include <vector>
#ifndef GAGGIMATE_HEADLESS
#include <display/ui/default/DefaultUI.h>
#endif

const IPAddress WIFI_AP_IP(4, 4, 4, 1); // the IP address the web server, Samsung requires the IP to be in public space
const IPAddress WIFI_SUBNET_MASK(255, 255, 255, 0); // no need to change: https://avinetworks.com/glossary/subnet-mask/

// VolumetricMeasurementSource and the scale-source role resolver live in
// ScaleSourceResolver.h (included above) so the routing logic stays a small,
// Arduino-free unit.

// Commands posted from any task; drained on the controller logic task. External
// callers (WebUI, LVGL, plugins, transport callbacks) MUST use
// postCommand() rather than calling the corresponding mutator directly so that
// process-state mutation only happens on a single task.
enum class CtrlCmd : uint8_t {
    ACTIVATE,
    DEACTIVATE,
    DEACTIVATE_CLEAR,
    CLEAR,
    ACTIVATE_GRIND,
    DEACTIVATE_GRIND,
    ACTIVATE_STANDBY,
    DEACTIVATE_STANDBY,
    SET_MODE,
    CHANGE_MODE,
    START_FLUSH,
    STOP_FLUSH,
    CANCEL_BREW_CONFIRM,
    BUTTON_STATE,
    RAISE_TEMP,
    LOWER_TEMP,
    RAISE_GRIND_TARGET,
    LOWER_GRIND_TARGET,
};

// What the display's standby label reports; shared with the web UI so headless users see the same thing.
enum SystemState {
    SYSTEM_STARTING,
    SYSTEM_WAITING_CONTROLLER,
    SYSTEM_READY,
    SYSTEM_UPDATING,
    SYSTEM_AUTOTUNING,
    SYSTEM_PROTOCOL_MISMATCH,
    SYSTEM_ERROR
};
const char *systemStateKey(SystemState state);

class Controller {
  public:
    Controller() = default;

    // Thread-safe: enqueue a command from any task. Non-blocking.
    void postCommand(CtrlCmd cmd, int32_t arg = 0);

    void setup();
    void connect();
    void loop();
    void loopLogic();
    void loopControl(bool urgent = false);

    void setMode(int newMode);
    void setTargetTemp(float temperature);
    void setPressureScale();
    void setScaleFactors();
    void setMachineHardware();
    bool isMachineHardwareReady() const {
        return !systemInfo.capabilities.dualBoiler ||
               (hardwareSessionReady && appliedHardwareHash == machineHardwareHash(settings.getMachineHardware()));
    }
    bool isMachineHardwareError() const { return hardwareConfigurationError; }
    void setPumpModelCoeffs();
    void setHeaterSettings();
    void setTargetGrindDuration(int duration);
    void setTargetGrindVolume(double volume);

    int getMode() const;

    float getTargetTemp() const;
    float getTargetSteamTemp() const;
    int getTargetGrindDuration() const;
    virtual float getCurrentTemp() const { return currentTemp.load(std::memory_order_relaxed); }
    virtual float getCurrentSteamTemp() const { return currentSteamTemp; }
    bool isActive() const;
    bool isGrindActive() const;
    bool isBrewStartPending() const {
#ifndef GAGGIMATE_DISABLE_HARDWARE_SCALE
        return brewTare.pending();
#else
        return false;
#endif
    }
    bool isBrewActive() const;
    bool isUpdating() const;
    bool isAutotuning() const;
    bool isReady() const;
    const char *getBrewStartError() const { return brewStartError.load(); }
#ifndef GAGGIMATE_DISABLE_HARDWARE_SCALE
    struct TareDiagnostics {
        BrewTareOperation::Snapshot operation;
        ScaleTareResult result;
        uint32_t receivedAt;
        bool accepted;
    };
    TareDiagnostics getTareDiagnostics() const {
        std::lock_guard<std::mutex> lock(tareDiagnosticsMutex);
        return {brewTare.snapshot(), lastTareResult, lastTareResultAt, lastTareResultAccepted};
    }
#endif
    bool isVolumetricAvailable() const;
    bool isSDCard() const { return sdcard; }
    virtual float getTargetPressure() const { return targetPressure; }
    virtual float getTargetFlow() const { return targetFlow; }
    virtual float getCurrentPressure() const { return pressure.load(std::memory_order_relaxed); }
    virtual float getCurrentPuckFlow() const { return currentPuckFlow; }
    virtual float getCurrentPumpFlow() const { return currentPumpFlow.load(std::memory_order_relaxed); }
    virtual float getCurrentPumpPower() const { return currentPumpPower; }
    bool hasControllerHeaterStatus() const { return controllerHeaterStatusKnown.load() && isReady(); }
    bool isControllerHeatingConfigured() const { return controllerHeatingConfigured.load(); }
    float getControllerTargetTemp() const {
        const float raw = controllerTargetTemp.load();
        return raw > 0 ? raw - settings.getTemperatureOffset() : 0;
    }
    virtual float getCurrentHeaterPower() const { return currentHeaterPower; }
    virtual float getCurrentPuckResistance() const { return currentPuckResistance; }
    virtual float getCurrentCoffeeVolume() const { return currentCoffeeVolume; }
    virtual float getCurrentWaterPumped() const { return currentWaterPumped; }

    bool isTaskHealthy() const { return is_task_healthy(eTaskGetState(logicTaskHandle)); }

    void autotune(int testTime, int samples, int heaterWattage);
    void startProcess(Process *process);
    // Thread-safe live brew target mutation for adapter-driven adaptive profiles.
    LiveBrewTargetApplyStatus applyLiveBrewTargetUpdate(const LiveBrewTargetUpdate &update);
#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL)
    // Thread-safe leased live brew target override with deadman timeout and Shadow Mode support.
    LiveBrewTargetApplyStatus applyLeasedLiveBrewTarget(const LiveBrewLeaseCommand &cmd, bool forceShadowMode = false);
#endif
    // Dereferencing the returned pointers requires holding getProcessLock(); the
    // logic task and control entry points can delete them at any time (GM-147).
    Process *getProcess() const { return currentProcess; }
    Process *getLastProcess() const { return lastProcess; }
    std::recursive_mutex &getProcessLock() const { return processMutex; }
    Settings &getSettings() { return settings; }
    void setOptimizerTransport(AutoTuning::OptimizerTransportPort *transport) { optimizerTransport = transport; }
    AutoTuning::OptimizerTransportPort *getOptimizerTransport() { return optimizerTransport; }
    AutoTuning::OptimizerTransportPort const *getOptimizerTransport() const { return optimizerTransport; }
#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL)
    void setOnBoardOptimizer(AutoTuning::OnBoardOptimizerPort *optimizer) { onBoardOptimizer = optimizer; }
    AutoTuning::OnBoardOptimizerPort *getOnBoardOptimizer() { return onBoardOptimizer; }
    AutoTuning::OnBoardOptimizerPort const *getOnBoardOptimizer() const { return onBoardOptimizer; }
    void setCommunityUploadPort(AutoTuning::CommunityUploadPort *port) { communityUploadPort = port; }
    AutoTuning::CommunityUploadPort *getCommunityUploadPort() { return communityUploadPort; }
    AutoTuning::CommunityUploadPort const *getCommunityUploadPort() const { return communityUploadPort; }
#endif
    void setAutoTuningRecordStore(AutoTuning::AutoTuningRecordStorePort *store) { autoTuningRecordStore = store; }
    AutoTuning::AutoTuningRecordStorePort *getAutoTuningRecordStore() const { return autoTuningRecordStore; }
    void setCompletedShotProjection(AutoTuning::CompletedShotProjectionPort *projection) {
        completedShotProjection = projection;
    }
    AutoTuning::CompletedShotProjectionPort *getCompletedShotProjection() const {
        return completedShotProjection;
    }
    ProfileManager *getProfileManager() { return profileManager; }
#ifndef GAGGIMATE_HEADLESS
    DefaultUI *getUI() const { return ui; }
    bool areGaugeSetpointsInside() const { return gaugeSetpointsInside; }
#endif
    bool isErrorState() const { return error > 0; }
    int getError() const { return error; }
    SystemState getSystemState() const;
    String getSystemStateMessage() const;

    // Event callback methods
    void updateLastAction();
    void raiseTemp();
    void lowerTemp();
    void toggleSteamHeater();
    void setBrewHeaterTestActive(bool active) { brewHeaterTestActive = active; }
    void toggleWaterValve();
    bool isWaterValveActive() const { return waterValveActive; }
    bool isSteamControlsAvailable() const { return systemInfo.capabilities.dualBoiler; }
    bool isSteamHeaterActive() const { return systemInfo.capabilities.dualBoiler ? steamHeaterActive : mode != MODE_STANDBY; }
    void raiseSteamTemp();
    void lowerSteamTemp();
    void raiseBrewTarget();
    void lowerBrewTarget();
    void raiseGrindTarget();
    void lowerGrindTarget();
    void activate(bool ignoreWarnings = false);
    void cancelBrewConfirm();
    void deactivate();
    void clear();
    void activateGrind();
    void deactivateGrind();
    void activateStandby();
    void deactivateStandby();
    void onOTAUpdate();
    void onScreenReady();
    void onTargetToggle();
    void onTargetChange(ProcessTarget target);
    void onProfileSave() const;
    void onProfileSaveAsNew();
    void onVolumetricMeasurement(double measurement, VolumetricMeasurementSource source);
    VolumetricMeasurementSource getActiveScaleSource() const;
    VolumetricMeasurementSource getEffectiveScaleSource() const;
    VolumetricMeasurementSource getGrindScaleSource() const;
    VolumetricMeasurementSource getPreferredScaleSource() const;
    bool isScaleSourceHealthy(VolumetricMeasurementSource source) const;
    String getActiveScaleSourceName() const;

    // --- Scale source roles --------------------------------------------------
    // Live snapshot of which sources are currently usable (BLE connected, HW
    // present/capable, predictive). Cheap: no mutex, just flag reads.
    ScaleAvailability scaleAvailability() const;
    // Source the active process is currently consuming weight from.
    VolumetricMeasurementSource getCurrentVolumetricSource() const { return currentVolumetricSource; }
    // What the brew / grind roles would resolve to right now (for display).
    VolumetricMeasurementSource getResolvedBrewSource() const {
        return ScaleSourceResolver::resolveBrewSource(settings.getScaleSource(), scaleAvailability());
    }
    VolumetricMeasurementSource getResolvedGrindSource() const { return ScaleSourceResolver::resolveGrindSource(scaleAvailability()); }
    // Volumetric availability for the grind-by-weight role (brew uses isVolumetricAvailable()).
    bool isGrindVolumetricAvailable() const;
#ifdef GAGGIMATE_DISABLE_HARDWARE_SCALE
    void setHardwareScalePresent(bool present) {
        (void)present;
        hardwareScalePresent = false;
    }
    bool isHardwareScalePresent() const { return false; }
#else
    void setHardwareScalePresent(bool present) { hardwareScalePresent = present; }
    bool isHardwareScalePresent() const { return hardwareScalePresent; }
    void scaleTare();
    void sendScaleCalibration(float c1, float c2);
    // Most-recent ScaleSample snapshot (rich health/stddev info), copied under mutex.
    ScaleSample getScaleSample() const;
    bool isHardwareScaleSampleHealthy(const ScaleSample &sample) const;
#endif
    bool isBluetoothScaleHealthy() const;
    bool isHardwareScaleHealthy() const;
    float getHardwareScaleCell1Weight() const { return hardwareScaleCell1Weight.load(); }
    float getHardwareScaleCell2Weight() const { return hardwareScaleCell2Weight.load(); }
    bool isHardwareScaleCell1Valid() const { return hardwareScaleCell1Valid.load(); }
    bool isHardwareScaleCell2Valid() const { return hardwareScaleCell2Valid.load(); }
    bool isBluetoothScaleHealthy(ScaleRole role) const;
    void noteBluetoothScaleMeasurement(ScaleRole role);
    void onFlush();
    void onFlushRelease(); // ends a hold-to-flush; no-op otherwise
    int getWaterLevel() const {
        if (tankLevelPresent)
            return tankLevelOK ? 100 : 0;
        int emptyDist = settings.getEmptyTankDistance();
        int fullDist  = settings.getFullTankDistance();
        if (emptyDist <= fullDist) return 0;
        float reversedLevel = static_cast<float>(emptyDist) -
                              static_cast<float>(std::min(emptyDist, tofDistance));
        int level = static_cast<int>((reversedLevel - fullDist) /
                                     static_cast<float>(emptyDist - fullDist) * 100.0f);
        return std::max(0, std::min(100, level));
    };
    int getTofDistance() const { return tofDistance; }

    void onVolumetricDelete();
    bool isLowWaterLevel() const { return getWaterLevel() < 20; };
    bool isTankLevelOK() const {
        if (tankLevelPresent)
            return tankLevelOK;
        return !usesAlbaTankLevel() || (hasTankLevelReading() && !isLowWaterLevel());
    }
    bool isSteamRefillTankLevelOK() const {
        if (tankLevelPresent)
            return tankLevelOK;
        return !settings.getAlbaRefillInterlock() || isTankLevelOK();
    }
    bool hasTankLevel() const { return tankLevelPresent || usesAlbaTankLevel(); }
    bool hasTankLevelReading() const {
        if (tankLevelPresent)
            return tankLevelKnown.load();
        return usesAlbaTankLevel() && tofLevelKnown.load() &&
               uint32_t(millis() - lastTofReading.load()) < ALBA_TANK_READING_TIMEOUT_MS;
    }
    bool hasSteamLevel() const { return systemInfo.capabilities.dualBoiler && settings.getSteamLevelEnabled(); }
    bool hasSteamLevelReading() const { return steamLevelKnown.load(); }
    bool isSteamBoilerLow() const { return steamBoilerLow; }
    bool isSteamSwitchOn() const { return steamSwitchOn; }
    bool isFlushPending() const { return flushPending; }
    WarningManager &getWarnings() { return warnings; }
    const WarningManager &getWarnings() const { return warnings; }

    SystemInfo getSystemInfo() const { return systemInfo; }
    UartDiagnostics getUartDiagnostics() const;
    ControllerDiagnostics getControllerDiagnostics() const { return comms.getControllerDiagnostics(); }

    GaggiMateClient *getClientController() { return &comms; }

  private:
    // Initialization methods
    void setupPanel();
    void seedSDCard();
    void setupBluetooth();
    void onControllerConnection(bool connected);
    void onSystemInfo(const char *hardware, const char *version, uint32_t protocolVersion, bool dimming, bool pressure,
                      bool ledControl, bool tof, bool dualBoiler, bool scale, std::vector<uint32_t> addons);
    // Connected to a controller too old to speak the framed protocol: drive the
    // same path as a protocol-version mismatch (OTA recovery only). infoJson is
    // the legacy INFO characteristic contents (hardware/version/capabilities).
    void onIncompatibleController(const String &infoJson);
    void setupWifi();
    void handleWifiEvents();

    // Functional methods
    void updateControl(bool urgent = false);
    // Switch the BLE connection interval based on whether a process is running.
    // force re-applies even if the desired state is unchanged (use on connect).
    void applyConnectionPriority(bool force = false);
    void drainCommandQueue();
    void startBrewProcess();
#ifndef GAGGIMATE_DISABLE_HARDWARE_SCALE
    void onHardwareScaleSample(const ScaleSample &sample);
    bool armHardwareScaleBrewTare();
    void pollHardwareScaleBrewTare();
    void cancelHardwareScaleBrewTare(const char *reason);
#endif

    struct DeferredProcessEvent {
        const char *id;
        int utility = -1;
    };
    using DeferredProcessEvents = std::vector<DeferredProcessEvent>;

    // Process lifecycle (GM-147): the *Locked helpers assume processMutex is held
    // and collect events for dispatch after unlocking.
    bool isActiveLocked() const { return currentProcess != nullptr && currentProcess->isActive(); }
    bool startProcessLocked(Process *process, DeferredProcessEvents &events);
    bool deactivateLocked(DeferredProcessEvents &events);
    // Keep the fast BLE interval until the controller acknowledges the stop batch.
    bool relaxPending = false;
    unsigned long relaxRequestedAt = 0;
    static constexpr unsigned long RELAX_TIMEOUT_MS = 1000;
    void clearLocked(DeferredProcessEvents &events);
    void dispatchEvents(const DeferredProcessEvents &events);

    // Event handlers
    void onTempRead(float temperature);
    void onPressureRead(float pressure);

    // Physical buttons (GM-200): raw edges -> ButtonHandler -> behavior handlers. `pressed`
    // false only reaches the handlers for latching switches; momentary presses toggle.
    ButtonHandler::Config buttonConfig() const;
    void onButtonEvent(uint8_t index, ButtonHandler::Event event);
    void runButtonBehavior(const String &behavior, bool pressed);
    void handleBrewButton(bool pressed);
    void handleSteamButton(bool pressed);
    void handleWaterButton(bool pressed);
    void handleFlushButton(bool pressed);
    void handleProfileButton(bool pressed, const String &id);
    void handleControllerButton(uint8_t index, bool pressed);
    void handleProfileUpdate();

    // Private Attributes
    Driver *driver = nullptr;
#ifndef GAGGIMATE_HEADLESS
    DefaultUI *ui = nullptr;
    bool gaugeSetpointsInside = false;
#endif
    GaggiMateClient comms;
    ButtonHandler buttons;
    hw_timer_t *timer = nullptr;
    Settings settings;
    PluginManager *pluginManager{};
    ProfileManager *profileManager{};
    AutoTuning::OptimizerTransportPort *optimizerTransport{};
#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL)
    AutoTuning::OnBoardOptimizerPort *onBoardOptimizer{};
    AutoTuning::CommunityUploadPort *communityUploadPort{};
#endif
    AutoTuning::AutoTuningRecordStorePort *autoTuningRecordStore{};
    AutoTuning::CompletedShotProjectionPort *completedShotProjection{};
    std::optional<StorageCoordinator::ProcessLease> processStorageLease;
    std::optional<StorageCoordinator::ProcessLease> pendingProcessStorageLease;
    WarningManager warnings;

    int mode = MODE_BREW;
    // Sensor scalars written from the UART poll callback (Arduino loop task) and
    // read from loopTask on Core 1; atomic to avoid torn reads / race-y glitches
    // in the brew control loop.
    std::atomic<float> currentTemp{0.0f};
    std::atomic<float> pressure{0.0f};
    std::atomic<float> currentSteamTemp{0.0f};
    float targetPressure = 0.0f;
    float currentPuckFlow = 0.0f;
    std::atomic<float> currentPumpFlow{0.0f};
    float currentPumpPower = 0.0f;
    float currentHeaterPower = 0.0f;
    std::atomic<float> controllerTargetTemp{0};
    std::atomic<bool> controllerHeatingConfigured{false}, controllerHeaterStatusKnown{false};
    float currentPuckResistance = 0.0f;
    float currentCoffeeVolume = 0.0f;
    std::atomic<float> currentWaterPumped{0.0f};
    float targetFlow = 0.0f;
    int tofDistance = 0;

    SystemInfo systemInfo{};

    // Last control values sent to the controller. updateControl() only
    // transmits changes immediately and refreshes the full state once a second.
    // Session revisions prevent a concurrent INFO/reset from being lost.
    BoilerCommand lastBoiler{};
    BoilerCommand lastBoiler2{};
    PumpCommand lastPump{};
    // Reused under processMutex; sendBatch copies the payloads into its queue.
    // Keep this large protobuf batch off the UI task's limited stack.
    gm::Payload controlBatch[8];
    RelayCommand lastRelay{};
    RelayCommand lastRefill{};
    RelayCommand lastWater{};
    bool lastAlt = false;
    std::atomic<bool> controlStateSent{false};
    std::atomic<bool> stateResendPending{false}; // set from comms threads, serviced in loop()
    unsigned long settleResendAt = 0;            // one full re-send once a fresh link has settled (0 = none)
    static const unsigned long STATE_SETTLE_RESEND_MS = 5000;
    void requestStateResend() { stateResendPending = true; }
    std::atomic<uint32_t> controlRevision{1};
    uint32_t sentControlRevision = 0;
    unsigned long lastFullControlSend = 0;
    static constexpr unsigned long CONTROL_REFRESH_MS = 1000;

    // BLE connection-interval priority: tight while a process runs, relaxed when
    // idle (frees radio airtime for Wi-Fi). Tracks the last requested state.
    bool connLowLatency = false;

    // Guards currentProcess/lastProcess lifecycle across tasks (UI, AsyncTCP, BLE
    // callbacks, logic task). Recursive: locked composites call locked primitives.
    mutable std::recursive_mutex processMutex;
    Process *currentProcess = nullptr;
    Process *lastProcess = nullptr;

    // External-mutation queue, drained on the controller logic task.
    QueueHandle_t cmdQueue = nullptr;

#ifndef GAGGIMATE_DISABLE_HARDWARE_SCALE
    // Most-recent ScaleSample, written from UART poll callback, read by getters.
    mutable SemaphoreHandle_t scaleSampleMutex = nullptr;
    ScaleSample lastScaleSample{};
    static constexpr float HARDWARE_SCALE_MAX_ABS_G = 5000.0f;
    static constexpr float HARDWARE_SCALE_MAX_STDDEV_G = 5.0f;
    BrewTareOperation brewTare;
    mutable std::mutex tareDiagnosticsMutex;
    ScaleTareResult lastTareResult{};
    uint32_t lastTareResultAt = 0;
    bool lastTareResultAccepted = false;
#endif

    unsigned long grindActiveUntil = 0;
    std::atomic<unsigned long> lastBluetoothMeasurement{0};
    unsigned long lastBrewBluetoothMeasurement = 0;
    unsigned long lastGrindBluetoothMeasurement = 0;
    unsigned long lastPing = 0;
    unsigned long lastInfoRequest = 0;
    unsigned long lastAction = 0;
    bool loaded = false;
    std::atomic<bool> updating{false};
    bool autotuning = false;
    bool isApConnection = false;
    bool wifiTimeConfigured = false;
    // WiFi up/down is signalled (flag only) from the Arduino WiFi event task and
    // acted on in loop(): doing server/socket/mDNS start-stop in that small-stack
    // callback corrupted the heap under load. See setupWifi() + loop().
    std::atomic<bool> wifiConnectedPending{false};
    std::atomic<bool> wifiDisconnectedPending{false};
    bool initialized = false;
    bool screenReady = false;
    bool waitingForController = false;
    unsigned long connectStartTime = 0;
    // Re-send the config burst for a few seconds after a (re)connect (see loop()).
    unsigned long configResendUntil = 0;
    unsigned long lastConfigResend = 0;
    static const unsigned long CONFIG_RESEND_WINDOW_MS = 8000;
    static const unsigned long CONFIG_RESEND_INTERVAL_MS = 1000;
    bool volumetricOverride = false;
    bool hardwareScalePresent = false;
    // INFO/capability payload has been read and applied (capability latched,
    // calibration sent, controller:ready fired). Decoupled from `connected` so a
    // PING that latches the connection early can't skip capability detection.
    std::atomic<bool> infoApplied{false};
    // controller:bluetooth:connect has been announced for this connection.
    bool connectionAnnounced = false;
    std::atomic<const char *> brewStartError{""};
    bool processCompleted = false;
    std::atomic<uint32_t> appliedHardwareHash{0};
    std::atomic<bool> hardwareSessionReady{false};
    std::atomic<bool> hardwareConfigurationError{false};
    std::atomic<bool> brewHeaterTestActive{false};
    bool steamHeaterActive = false;
    bool steamReady = false;
    bool steamSwitchOn = false;
    bool flushPending = false; // no flush since entering brew mode, waking up, or the last shot
    bool waterValveActive = false;
    bool waterButtonPressed = false;
    bool sdcard = false;
    void onSteamLevelRead(bool low);
    bool steamBoilerLow = false;
    bool usesAlbaTankLevel() const {
        return systemInfo.capabilities.dualBoiler && !settings.getTankLevelEnabled() && systemInfo.capabilities.tof;
    }
    // Alba reports a filtered distance every five seconds; tolerate two missed
    // reports before preventing refill on a stale reading.
    static constexpr uint32_t ALBA_TANK_READING_TIMEOUT_MS = 15000;
    std::atomic<bool> tofLevelKnown{false};
    std::atomic<uint32_t> lastTofReading{0};
    std::atomic<bool> tankLevelKnown{false};
    std::atomic<bool> steamLevelKnown{false};
    bool tankLevelPresent = false;
    bool tankLevelOK = true;
    unsigned long steamRefillClearedAt = 0;
    bool steamRefillPostClear = false;
    int error = 0;

    // Source the active process consumes weight from; set per-process in
    // activate()/activateGrind() via the role resolver.
    VolumetricMeasurementSource currentVolumetricSource = VolumetricMeasurementSource::INACTIVE;
    // Source retained with lastProcess so eligible movable scales can provide
    // post-stop carryover measurements without reopening the active source.
    VolumetricMeasurementSource lastVolumetricSource = VolumetricMeasurementSource::INACTIVE;
    static const unsigned long BLUETOOTH_MEASUREMENT_GRACE_MS = 2000;
    std::atomic<unsigned long> lastHardwareMeasurement{0};
#ifdef NIGHTLY_BUILD
    // The virtual scale runs in parallel with a physical scale. If the selected
    // physical source stops reporting, preserve continuity by applying the
    // estimator's change since the last good physical measurement.
    double latestFlowEstimation = 0.0;
    double estimatorAtLastPhysicalMeasurement = 0.0;
    double lastPhysicalMeasurement = 0.0;
    double flowEstimationOffset = 0.0;
    bool flowEstimationValid = false;
    bool physicalMeasurementValid = false;
    bool physicalEstimatorBaselineValid = false;
#endif
    std::atomic<float> hardwareScaleCell1Weight{0.0f};
    std::atomic<float> hardwareScaleCell2Weight{0.0f};
    std::atomic<bool> hardwareScaleCell1Valid{false};
    std::atomic<bool> hardwareScaleCell2Valid{false};
    static const unsigned long BLUETOOTH_GRACE_PERIOD_MS = 1500; // 1.5 second grace period
    static const unsigned long HARDWARE_GRACE_PERIOD_MS = 1500;
    static const unsigned long CONTROLLER_WAITING_TIMEOUT_MS = 10000;

    xTaskHandle logicTaskHandle = nullptr;

    static void loopLogicTask(void *arg);
};

#endif // CONTROLLER_H
