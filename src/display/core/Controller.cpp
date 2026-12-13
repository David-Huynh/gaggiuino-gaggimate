#include "Controller.h"
#include "ArduinoJson.h"
#include "esp_coexist.h"
#include "esp_heap_caps.h"
#include "esp_sntp.h"
#include "esp_task_wdt.h"
#include <LittleFS.h>
#include <SD_MMC.h>
#include <algorithm>
#include <cmath>
#include <ctime>
#include <limits>
#include <display/config.h>
#include <display/core/PredictiveDelayPolicy.h>
#include <display/core/constants.h>
#include <display/core/process/BrewProcess.h>
#include <display/core/process/GrindProcess.h>
#include <display/core/process/PumpProcess.h>
#include <display/core/process/SteamProcess.h>
#include <display/core/static_profiles.h>
#include <display/core/zones.h>
#include <display/plugins/AutoWakeupPlugin.h>
#ifndef GAGGIMATE_SIM
#include <display/plugins/AutoTuningCapturePlugin.h>
#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL)
#include <display/plugins/OnBoardEspressoRLPlugin.h>
#endif
#endif
#include <display/plugins/BoilerFillPlugin.h>
#include <display/plugins/CleaningSchedulePlugin.h>
#include <display/plugins/LedControlPlugin.h>
#include <display/plugins/SetupWizardPlugin.h>
#include <display/plugins/LocalAutoTuningStorePlugin.h>
#include <display/plugins/ShotHistoryPlugin.h>
#include <display/plugins/SmartDosePlugin.h>
#include <display/plugins/SmartGrindPlugin.h>
#include <display/plugins/WebUIPlugin.h>
#include <display/plugins/mahlkonig/MahlkonigPlugin.h>
#include <display/util/FsUtil.h>
#ifndef GAGGIMATE_SIM // network/BLE plugins are device-only
#include <display/plugins/BLEScalePlugin.h>
#ifndef GAGGIMATE_DISABLE_HOMEKIT
#include <display/plugins/HomekitPlugin.h>
#endif
#include <display/plugins/ImprovPlugin.h>
#include <display/plugins/MQTTPlugin.h>
#include <display/plugins/NetworkWatchdogPlugin.h>
#ifndef GAGGIMATE_HEADLESS
#include <display/plugins/AutoTuningPreferencePlugin.h>
#endif
#include <display/plugins/WifiStaWatchdogPlugin.h>
#include <display/plugins/mDNSPlugin.h>
#endif
#if defined(GAGGIMATE_UART_COMMS) && !defined(GAGGIMATE_DISABLE_HARDWARE_SCALE) && !defined(GAGGIMATE_SIM)
#include <display/plugins/HWScalePlugin.h>
#endif
#include <display/util/PsramAllocator.h>
#if defined(GAGGIMATE_HEADLESS)
#include <display/drivers/HeadlessDriver.h>
#elif defined(GAGGIMATE_SIM)
#include <SdlDriver.h> // desktop SDL panel stands in for the hardware drivers
#else
#include <Preferences.h>
#include <display/drivers/AmoledDisplayDriver.h>
#include <display/drivers/LilyGoDriver.h>
#include <display/drivers/WaveshareDriver.h>
#endif

const String LOG_TAG = F("Controller");
constexpr uint32_t ADDON_HW_SCALE = 8;
constexpr double DISPLAY_NEGATIVE_WEIGHT_THRESHOLD = -0.1;

float normalizeWeightForDisplay(double measurement) {
    return measurement <= 0.0 && measurement > DISPLAY_NEGATIVE_WEIGHT_THRESHOLD ? 0.0f : static_cast<float>(measurement);
}

namespace {
// Only genuine safety/runtime faults latch the controller into an error state
// (which blocks brewing until cleared). The STM32 reports exactly one such fault
// today: thermal runaway. Everything else arriving via EVT,ERR (framing/transport
// glitches, an unknown/garbled command line) is a transient comms hiccup and must
// not stop the machine — see registerRemoteErrorCallback.
inline bool isLatchingError(int code) { return code == static_cast<int>(ERROR_CODE_RUNAWAY); }
} // namespace

struct CtrlCmdMsg {
    CtrlCmd type;
    int32_t arg;
};

void Controller::postCommand(CtrlCmd cmd, int32_t arg) {
    if (cmdQueue == nullptr) {
        if (cmd == CtrlCmd::ACTIVATE)
            brewStartError.store("controller_not_ready");
        return;
    }
    CtrlCmdMsg msg{cmd, arg};
    if (xQueueSend(cmdQueue, &msg, 0) != pdTRUE) {
        if (cmd == CtrlCmd::ACTIVATE)
            brewStartError.store("queue_full");
        ESP_LOGW(LOG_TAG.c_str(), "Controller cmdQueue full, dropped cmd=%u", static_cast<unsigned>(cmd));
        return;
    }
    if (logicTaskHandle != nullptr)
        xTaskNotifyGive(logicTaskHandle);
}

void Controller::drainCommandQueue() {
    if (cmdQueue == nullptr) {
        return;
    }
    CtrlCmdMsg msg;
    while (xQueueReceive(cmdQueue, &msg, 0) == pdTRUE) {
        switch (msg.type) {
        case CtrlCmd::ACTIVATE:
            activate(msg.arg != 0);
            break;
        case CtrlCmd::DEACTIVATE:
            deactivate();
            break;
        case CtrlCmd::DEACTIVATE_CLEAR:
            deactivate();
            clear();
            break;
        case CtrlCmd::CLEAR:
            clear();
            break;
        case CtrlCmd::ACTIVATE_GRIND:
            activateGrind();
            break;
        case CtrlCmd::DEACTIVATE_GRIND:
            deactivateGrind();
            break;
        case CtrlCmd::ACTIVATE_STANDBY:
            activateStandby();
            break;
        case CtrlCmd::DEACTIVATE_STANDBY:
            deactivateStandby();
            break;
        case CtrlCmd::SET_MODE:
            setMode(static_cast<int>(msg.arg));
            break;
        case CtrlCmd::CHANGE_MODE:
            deactivate();
            clear();
            setMode(static_cast<int>(msg.arg));
            break;
        case CtrlCmd::CANCEL_BREW_CONFIRM:
            cancelBrewConfirm();
            break;
        case CtrlCmd::STOP_FLUSH:
            onFlushRelease();
            break;
        case CtrlCmd::START_FLUSH:
            onFlush();
            break;
        case CtrlCmd::BUTTON_STATE:
            handleControllerButton(static_cast<uint8_t>((msg.arg >> 1) & 0xFF), (msg.arg & 1) != 0);
            break;
        case CtrlCmd::RAISE_TEMP:
            raiseTemp();
            break;
        case CtrlCmd::LOWER_TEMP:
            lowerTemp();
            break;
        case CtrlCmd::RAISE_GRIND_TARGET:
            raiseGrindTarget();
            break;
        case CtrlCmd::LOWER_GRIND_TARGET:
            lowerGrindTarget();
            break;
        }
    }
}

void Controller::setup() {
    mode = settings.getStartupMode();
#ifndef GAGGIMATE_DISABLE_HARDWARE_SCALE
    scaleSampleMutex = xSemaphoreCreateMutex();
#endif
    cmdQueue = xQueueCreate(16, sizeof(CtrlCmdMsg));

    // Web assets are served from this partition. LittleFS (not SPIFFS): SPIFFS
    // has no directory tree, so stat()/exists() is O(whole filesystem) and a
    // miss scans every page -- the web handler does that synchronously in the
    // async_tcp task for every request, which under a multi-tab load burst
    // pegged CPU0 for >5s and tripped the task watchdog (reboot). LittleFS
    // lookups are O(path). maxOpenFiles 16 for concurrent asset serving. [GM-90]
    if (!LittleFS.begin(true, "/littlefs", 16)) {
        Serial.println(F("An Error has occurred while mounting LittleFS"));
    }

#if defined(GAGGIMATE_N16R8)
    // Route plugin/profile/webserver heap objects into PSRAM during setup so scarce
    // internal DRAM stays unfragmented for Wi-Fi, BLE, and FreeRTOS task stacks (OTA).
    if (psramFound()) {
        constexpr size_t internalHeapPreferenceBytes = 128;
        heap_caps_malloc_extmem_enable(internalHeapPreferenceBytes);
    }
#endif

    setupPanel();

    pluginManager = new PluginManager();
    warnings.setup(this);
#ifndef GAGGIMATE_HEADLESS
    ui = new DefaultUI(this, driver, pluginManager);
#endif
    if (driver->supportsSDCard() && driver->installSDCard()) {
        sdcard = true;
        ESP_LOGI(LOG_TAG, "SD Card detected and mounted");
        ESP_LOGI(LOG_TAG, "Used: %lluMB, Capacity: %lluMB", SD_MMC.usedBytes() / 1024 / 1024, SD_MMC.cardSize() / 1024 / 1024);
        seedSDCard();
    }
    FS *fs = &LittleFS;
    if (sdcard) {
        fs = &SD_MMC;
    }
    profileManager = new ProfileManager(fs, "/p", settings, pluginManager);
    profileManager->setup();
#ifndef GAGGIMATE_SIM // mDNS/HomeKit are device-only
#ifndef GAGGIMATE_DISABLE_HOMEKIT
    if (settings.isHomekit())
        pluginManager->registerPlugin(new HomekitPlugin(settings.getWifiSsid(), settings.getWifiPassword()));
    else
#endif
        pluginManager->registerPlugin(new mDNSPlugin());
#endif
    if (settings.isBoilerFillActive()) {
        pluginManager->registerPlugin(new BoilerFillPlugin());
    }
    if (settings.isSmartGrindActive()) {
        pluginManager->registerPlugin(new SmartGrindPlugin());
    }
#ifndef GAGGIMATE_SIM // MQTT/HomeAssistant is device-only
    // The optimizer transport must exist even when legacy Home Assistant MQTT
    // is disabled, including when off-board optimization is enabled at runtime.
    pluginManager->registerPlugin(new MQTTPlugin());
#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL)
    // Register OnBoardEspressoRL before UI plugins so decision_persisted / control_persisted
    // flags are populated before WebUIPlugin or AutoTuningPreferencePlugin read them.
    pluginManager->registerPlugin(&OnBoardEspressoRL);
#endif
#ifndef GAGGIMATE_HEADLESS
    pluginManager->registerPlugin(new AutoTuningPreferencePlugin());
#endif
#endif
    pluginManager->registerPlugin(new WebUIPlugin());
    if (settings.isMahlkonigActive()) {
        pluginManager->registerPlugin(new MahlkonigPlugin());
    }
#ifndef GAGGIMATE_SIM
    pluginManager->registerPlugin(&AutoTuningCapture);
#endif
    pluginManager->registerPlugin(&ShotHistory);
    pluginManager->registerPlugin(&LocalAutoTuningStore);
#ifndef GAGGIMATE_SIM // WiFi watchdogs and BLE scales are device-only
    pluginManager->registerPlugin(new NetworkWatchdogPlugin());
    pluginManager->registerPlugin(new WifiStaWatchdogPlugin());
    pluginManager->registerPlugin(new ImprovPlugin());
#endif
#ifndef GAGGIMATE_SIM
    pluginManager->registerPlugin(&BLEScales);
#if defined(GAGGIMATE_UART_COMMS) && !defined(GAGGIMATE_DISABLE_HARDWARE_SCALE)
    pluginManager->registerPlugin(&HWScale);
#endif
#endif
    if (settings.isSmartDoseActive()) {
        pluginManager->registerPlugin(&SmartDose);
    }
    pluginManager->registerPlugin(new LedControlPlugin());
    pluginManager->registerPlugin(new AutoWakeupPlugin());
    pluginManager->registerPlugin(new CleaningSchedulePlugin());
    pluginManager->registerPlugin(new SetupWizardPlugin());
    pluginManager->setup(this);

    pluginManager->on("profiles:profile:save", [this](Event const &event) {
        String id = event.getString("id");
        if (id == profileManager->getSelectedProfile().id) {
            this->handleProfileUpdate();
        }
    });

    pluginManager->on("profiles:profile:select", [this](Event const &event) { this->handleProfileUpdate(); });

    // When the user cycles the brew scale source from the UI/WebUI we tear down
    // any in-flight process so the next start resolves the source cleanly.
    // Without this, Controller::currentVolumetricSource can hold a value that no
    // longer matches the selected source ("brew button does nothing" after
    // cycling away from Predictive).
    settings.setOnScaleSourceChange([this](int) {
        postCommand(CtrlCmd::DEACTIVATE_CLEAR);
    });
    buttons.setCallback([this](uint8_t index, ButtonHandler::Event event) { onButtonEvent(index, event); });

#ifndef GAGGIMATE_HEADLESS
    ui->init();
#endif
    this->onScreenReady();

    updateLastAction();
    xTaskCreatePinnedToCore(loopLogicTask, "Controller::loopLogic", 6144, this, 3, &logicTaskHandle, 0);
    esp_task_wdt_add(logicTaskHandle);
}

void Controller::onScreenReady() { screenReady = true; }

void Controller::onTargetToggle() { settings.setVolumetricTarget(!settings.isVolumetricTarget()); }

void Controller::onTargetChange(ProcessTarget target) { settings.setVolumetricTarget(target == ProcessTarget::VOLUMETRIC); }

void Controller::connect() {
    lastPing = millis();
    connectStartTime = millis();
    pluginManager->trigger("controller:startup");

#if defined(GAGGIMATE_N16R8)
    // Keep the SDK's default internal-heap preference during radio startup, then
    // return ordinary buffers to PSRAM so internal DRAM stays roomy for task stacks.
    if (psramFound()) {
        heap_caps_malloc_extmem_enable(4096);
    }
#endif
    setupWifi();
    setupBluetooth();
#if defined(GAGGIMATE_N16R8)
    if (psramFound()) {
        constexpr size_t internalHeapPreferenceBytes = 128;
        heap_caps_malloc_extmem_enable(internalHeapPreferenceBytes);
    }
#endif
    pluginManager->on("ota:update:start", [this](Event const &) {
        updating = true;
        activateStandby();
        updateControl(true);
    });
    pluginManager->on("ota:update:end", [this](Event const &) { this->updating = false; });

    updateLastAction();
    initialized = true;
}

#if !defined(GAGGIMATE_HEADLESS) && !defined(GAGGIMATE_SIM)
// NVS values for the cached panel detection result (GM-140) — only append, never renumber
enum PanelModel : uint8_t { PANEL_UNKNOWN = 0, PANEL_LILYGO = 1, PANEL_AMOLED = 2, PANEL_WAVESHARE = 3 };
#endif

// Hidden, so an interrupted copy still counts as an empty card and is retried on next boot.
static constexpr const char *SD_SEED_MARKER = "/.gm-seeding";

void Controller::seedSDCard() {
    if (!fs_util::isEmptyVolume(SD_MMC) && !SD_MMC.exists(SD_SEED_MARKER))
        return;
    ESP_LOGI(LOG_TAG, "Empty SD card, copying data from internal flash");
    File marker = SD_MMC.open(SD_SEED_MARKER, "w");
    if (marker)
        marker.close();
    bool ok = true;
    for (const char *dir : {"/p", "/h", "/m"}) {
        if (LittleFS.exists(dir))
            ok = fs_util::copyTree(LittleFS, SD_MMC, dir) && ok;
    }
    if (ok) {
        SD_MMC.remove(SD_SEED_MARKER);
        ESP_LOGI(LOG_TAG, "SD card seeded from internal flash");
    } else {
        ESP_LOGE(LOG_TAG, "Failed to seed SD card from internal flash, retrying next boot");
    }
}

void Controller::setupPanel() {
#if defined(GAGGIMATE_HEADLESS)
    driver = HeadlessDriver::getInstance(); // no panel, only the board's SD slot and controller UART
    driver->init();
#elif defined(GAGGIMATE_SIM)
    driver = SdlDriver::getInstance(); // desktop SDL panel
    driver->init();
#else
    // The panel can't change after flashing, so cache the detection result in NVS
    // and skip the multi-second probing chain on subsequent boots (GM-140).
    auto flashLease = StorageCoordinator::instance().acquireFlash();
    Preferences panelPrefs;
    panelPrefs.begin("panel", false);
    uint8_t model = panelPrefs.getUChar("driver", PANEL_UNKNOWN);
    if (model != PANEL_UNKNOWN) {
        // Drop the cache before init so a crash here falls back to full detection
        panelPrefs.remove("driver");
        switch (model) {
        case PANEL_LILYGO:
            driver = LilyGoDriver::getInstance();
            break;
        case PANEL_AMOLED:
            if (AmoledDisplayDriver::getInstance()->selectVariant(panelPrefs.getChar("variant", -1)))
                driver = AmoledDisplayDriver::getInstance();
            break;
        case PANEL_WAVESHARE:
            driver = WaveshareDriver::getInstance();
            break;
        }
    }
    if (driver == nullptr) {
        if (LilyGoDriver::getInstance()->isCompatible()) {
            driver = LilyGoDriver::getInstance();
            model = PANEL_LILYGO;
        } else if (AmoledDisplayDriver::getInstance()->isCompatible()) {
            driver = AmoledDisplayDriver::getInstance();
            model = PANEL_AMOLED;
            panelPrefs.putChar("variant", AmoledDisplayDriver::getInstance()->getVariant());
        } else if (WaveshareDriver::getInstance()->isCompatible()) {
            driver = WaveshareDriver::getInstance();
            model = PANEL_WAVESHARE;
        } else {
            Serial.println("No compatible display driver found");
            delay(10000);
            ESP.restart();
        }
    }
    if (driver != nullptr && model == PANEL_AMOLED) {
        ESP_LOGI(LOG_TAG, "AMOLED/OLED driver loaded, setting indicators visibility to inside position");
        gaugeSetpointsInside = true;
    } else {
        ESP_LOGI(LOG_TAG, "Default LCD / LillyGo driver loaded, setting indicators visibility to outside position");
        gaugeSetpointsInside = false;
    }
    driver->init();
    panelPrefs.putUChar("driver", model);
    panelPrefs.end();
#endif
}

// Parse a comma-separated float string ("a,b,c,d") into `out`. Missing fields
// are left at `def` -- used so pump-model coeffs can carry NaN to signal
// two-point flow-measurement mode, and an absent PID Kf defaults to 0.
static void parseFloatCsv(const String &csv, float *out, size_t count, float def) {
    for (size_t i = 0; i < count; i++)
        out[i] = def;
    int start = 0;
    for (size_t i = 0; i < count; i++) {
        if (start > csv.length())
            break;
        int comma = csv.indexOf(',', start);
        String token = (comma < 0) ? csv.substring(start) : csv.substring(start, comma);
        token.trim();
        if (token.length() > 0)
            out[i] = token.toFloat();
        if (comma < 0)
            break;
        start = comma + 1;
    }
}

void Controller::setupBluetooth() {
#ifdef GAGGIMATE_UART_COMMS
    comms.enableUart(GAGGIMATE_UART_RX_PIN, GAGGIMATE_UART_TX_PIN, Serial2, GAGGIMATE_UART_BAUD);
#else
    if (driver->supportsUART()) {
        const UartConf uart = driver->getUARTConf();
        comms.enableUart(uart.rxPin, uart.txPin);
    }
#endif
#ifndef GAGGIMATE_DISABLE_HARDWARE_SCALE
    brewTare.seed(esp_random());
#endif
    comms.onSendFailed([this]() { requestStateResend(); });
    comms.onConnectionChanged([this](bool connected) { onControllerConnection(connected); });
    comms.onSystemInfo([this](const char *hardware, const char *version, uint32_t protocolVersion, bool dimming, bool pressure,
                              bool ledControl, bool tof, bool dualBoiler, bool scale, std::vector<uint32_t> addons) {
        onSystemInfo(hardware, version, protocolVersion, dimming, pressure, ledControl, tof, dualBoiler, scale, addons);
    });
    comms.onIncompatibleController([this](const String &info) { onIncompatibleController(info); });
    pluginManager->on("ota:update:start", [this](Event const &event) {
        // A wired controller link needs no radio time, so the download keeps its Wi-Fi share.
        if (event.getString("component") != "display" && comms.getLinkType() != LinkType::Uart) {
            connLowLatency = true;
            comms.setLowLatency(true);
            esp_coex_preference_set(ESP_COEX_PREFER_BT);
        }
    });
    pluginManager->on("ota:update:end", [this](Event const &) { applyConnectionPriority(true); });
    pluginManager->on("controller:brew:prestart", [this](Event const &) {
        if (systemInfo.capabilities.hwScale && !systemInfo.capabilities.scale) comms.tareHardwareScale();
    });
    pluginManager->on("controller:grind:start", [this](Event const &) {
        if (systemInfo.capabilities.hwScale && !systemInfo.capabilities.scale) comms.tareHardwareScale();
    });
    comms.onSensorData([this](float temp, float temp2, float pressure, float puckFlow, float pumpFlow, float puckResistance, float pumpPower,
                              float heaterPower, float waterPumped, float remoteTarget, bool heatingConfigured) {
        controllerTargetTemp.store(remoteTarget);
        controllerHeatingConfigured.store(heatingConfigured);
        controllerHeaterStatusKnown.store(true);
        onTempRead(temp);
        onPressureRead(pressure);
        this->currentSteamTemp = temp2;
        this->currentPuckFlow = puckFlow;
        this->currentPumpFlow.store(pumpFlow, std::memory_order_relaxed);
        this->currentPumpPower = pumpPower;
        this->currentHeaterPower = heaterPower;
        this->currentPuckResistance = puckResistance;
        this->rawWaterPumped.store(waterPumped, std::memory_order_relaxed);
        pluginManager->trigger("pump:puck-flow:change", "value", puckFlow);
        pluginManager->trigger("pump:flow:change", "value", pumpFlow);
        pluginManager->trigger("pump:puck-resistance:change", "value", puckResistance);
        pluginManager->trigger("pump:volume:change", "value", waterPumped);
    });
    comms.onMachineHardware([this](uint32_t hash, bool ready, bool error) {
        const bool wasReady = isMachineHardwareReady();
        appliedHardwareHash = hash;
        hardwareSessionReady = ready;
        hardwareConfigurationError = error;
        if (!wasReady && isMachineHardwareReady() && !error)
            requestStateResend();
    });
    comms.onTankLevel([this](bool present, bool full) {
        tankLevelPresent = present;
        tankLevelOK = full;
        tankLevelKnown = present;
    });
    comms.onSteamLevel([this](bool low) { onSteamLevelRead(low); });
    comms.onButtonState([this](uint8_t index, bool pressed) {
        if (index == 3) {
            onSteamLevelRead(pressed);
            return;
        }
        ESP_LOGV(LOG_TAG, "Button %d changed to %d", index, pressed);
        buttons.setConfig(buttonConfig()); // settings may have changed since the last edge
        const int32_t packed = (static_cast<int32_t>(index) << 1) | (pressed ? 1 : 0);
        postCommand(CtrlCmd::BUTTON_STATE, packed);
    });
    comms.onError([this](int error) {
        // Autotune timeout = info-level, not runaway. Controller already
        // preserved NVS PID. Clear autotuning flag, fire dedicated Web UI
        // event. Don't latch this->error (would gate future setupBluetooth).
        if (error == ERROR_CODE_AUTOTUNE_TIMEOUT) {
            ESP_LOGW(LOG_TAG, "Autotune timed out — previous PID preserved");
            autotuning = false;
            pluginManager->trigger("controller:autotune:failed");
            return;
        }
        // Liveness timeouts are handled by the ping logic and never latch.
        if (error == static_cast<int>(ERROR_CODE_TIMEOUT)) {
            return;
        }
        // Transport/protocol glitches (framing errors, an unknown/garbled command
        // line — far more frequent on hardware-scale builds because of the HX711
        // bus timing) must NOT be treated as a latching safety fault. Historically
        // EVT,ERR,UNKNOWN_CMD shared code 4 with RUNAWAY, so one bad command would
        // wedge brewing until a power cycle. Log + count for visibility; do not
        // stop the machine.
        if (!isLatchingError(error)) {
            static uint32_t transportErrCount = 0;
            ++transportErrCount;
            ESP_LOGW(LOG_TAG, "Ignoring non-latching remote error %d (transport glitch; count=%lu)", error,
                     static_cast<unsigned long>(transportErrCount));
            return;
        }
        if (error != this->error) {
            this->error = error;
            deactivate();
            setMode(MODE_STANDBY);
            pluginManager->trigger(F("controller:error"));
            ESP_LOGE(LOG_TAG, "Received error %d", error);
        }
    });
    comms.onAutotuneResult([this](float Kp, float Ki, float Kd, float Kf) {
        ESP_LOGI(LOG_TAG, "Received autotune values: Kp=%.3f, Ki=%.3f, Kd=%.3f, Kf=%.3f (combined)", Kp, Ki, Kd, Kf);
        // Guard: older controller firmware could emit zero/NaN gains (#672
        // class). Reject — keep existing PID, surface as "Autotune Failed".
        if (!std::isfinite(Kp) || !std::isfinite(Ki) || !std::isfinite(Kd) || !std::isfinite(Kf) || Kp <= 0.0f ||
            (Kp + Ki + Kd) <= 0.0f) {
            ESP_LOGW(LOG_TAG, "Rejecting autotune result: invalid gains, preserving existing PID");
            autotuning = false;
            pluginManager->trigger("controller:autotune:failed");
            return;
        }
        char pid[64];
        // Store in simplified format with combined Kf
        snprintf(pid, sizeof(pid), "%.3f,%.3f,%.3f,%.3f", Kp, Ki, Kd, Kf);
        settings.setPid(String(pid));
        pluginManager->trigger("controller:autotune:result");
        autotuning = false;
    });
    comms.onVolumetricMeasurement(
        [this](float value) { onVolumetricMeasurement(value, VolumetricMeasurementSource::FLOW_ESTIMATION); });
#ifndef GAGGIMATE_DISABLE_HARDWARE_SCALE
    comms.onScaleSample([this](const ScaleSample &sample) { onHardwareScaleSample(sample); });
    comms.onWeightMeasurement([this](float weight) {
        ScaleSample sample{};
        sample.weightG = weight;
        sample.stddevG = 0.0f;
        sample.ch1G = weight;
        sample.ch2G = 0.0f;
        sample.ch1StdG = 0.0f;
        sample.ch2StdG = 0.0f;
        sample.healthBits = SCALE_HEALTH_OK;
        onHardwareScaleSample(sample);
    });
    comms.onScaleOffsets([this](const ScaleTareResult &result) {
        const bool success = result.validSuccess();
        const uint32_t receivedAt = millis();
        const bool accepted = result.requestId == 0 ||
                              (isReady() && brewTare.complete(result.requestId,
                                  success && !(result.healthBits & SCALE_HEALTH_NOT_CALIBRATED), receivedAt));
        {
            std::lock_guard<std::mutex> lock(tareDiagnosticsMutex);
            lastTareResult = result;
            lastTareResultAt = receivedAt;
            lastTareResultAccepted = accepted;
        }
        if (result.requestId != 0) {
            if (!accepted)
                return;
            if (logicTaskHandle != nullptr)
                xTaskNotifyGive(logicTaskHandle);
        }
        if (success) {
            settings.setScaleOffset1(result.offset1);
            settings.setScaleOffset2(result.offset2);
        }
        Event ev;
        ev.id = "controller:scale:tare:done";
        ev.setInt("success", success ? 1 : 0);
        ev.setFloat("offset1", static_cast<float>(result.offset1));
        ev.setFloat("offset2", static_cast<float>(result.offset2));
        ev.setFloat("std1", result.stddev1);
        ev.setFloat("std2", result.stddev2);
        ev.setInt("healthBits", result.healthBits);
        pluginManager->trigger(ev);
    });
    comms.onScaleCalibrationResult([this](uint8_t channel, float calibration) {
        const long now = static_cast<long>(time(nullptr));
        if (channel == 1) {
            settings.setScaleCalibration1(calibration);
            settings.setScaleCalTimestamp1(now);
            settings.setScaleCalStddev1(0.0f);
        } else if (channel == 2) {
            settings.setScaleCalibration2(calibration);
            settings.setScaleCalTimestamp2(now);
            settings.setScaleCalStddev2(0.0f);
        }
        pluginManager->trigger("controller:scale:calibrated", "channel", static_cast<int>(channel));
        Event ev;
        ev.id = "controller:scale:cal:done";
        ev.setInt("channel", static_cast<int>(channel));
        ev.setFloat("factor", calibration);
        ev.setFloat("stddevG", 0.0f);
        ev.setInt("success", 1);
        ev.setInt("errorCode", 0);
        pluginManager->trigger(ev);
        ESP_LOGI(LOG_TAG, "Scale ch%d calibration result: %.6f", channel, calibration);
    });
#endif
#ifndef GAGGIMATE_DISABLE_HARDWARE_SCALE
    comms.onScaleMeasurement([this](float value, float cell1Weight, float cell2Weight, bool cell1Valid, bool cell2Valid) {
        hardwareScaleCell1Weight.store(normalizeWeightForDisplay(cell1Weight));
        hardwareScaleCell2Weight.store(normalizeWeightForDisplay(cell2Weight));
        hardwareScaleCell1Valid.store(cell1Valid);
        hardwareScaleCell2Valid.store(cell2Valid);
        // An unavailable/faulted controller-side scale sends invalid cell flags.
        // Do not treat that sentinel message as fresh weight data; otherwise the
        // display-side health timeout can never expire.
        if ((cell1Valid || cell2Valid) && std::isfinite(value)) {
            lastHardwareMeasurement = millis();
            hardwareScalePresent = true;
            onVolumetricMeasurement(value, VolumetricMeasurementSource::HARDWARE_SCALE);
        }
    });
#endif
    comms.onTofMeasurement([this](uint32_t value) {
        if (value >= 0xFFFF) {
            tofLevelKnown = false;
            return;
        }
        tofDistance = static_cast<int>(value);
        lastTofReading = millis();
        tofLevelKnown = true;
        ESP_LOGV(LOG_TAG, "Received new TOF distance: %d", tofDistance);
        pluginManager->trigger("controller:tof:change", "value", tofDistance);
    });
    pluginManager->on("settings:changed", [this](Event const &) {
#ifndef GAGGIMATE_DISABLE_HARDWARE_SCALE
        if (comms.isConnected() && systemInfo.capabilities.scale) {
            comms.sendScaleCalibration(settings.getScaleCalibration1(), settings.getScaleCalibration2(), settings.getScaleOffset1(),
                                       settings.getScaleOffset2());
        }
#endif
    });
    // Register every callback before starting the UART receive task.
#ifdef GAGGIMATE_UART_COMMS
    pluginManager->trigger("controller:uart:init");
#else
    pluginManager->trigger("controller:bluetooth:init");
#endif
    comms.init("GPBLC");
}

void Controller::onControllerConnection(bool connected) {
    const bool wasReady = infoApplied.exchange(false);
    controllerHeaterStatusKnown.store(false);
    hardwareSessionReady = false;
    tankLevelKnown = false;
    tofLevelKnown = false;
    steamLevelKnown = false;
    controlRevision.fetch_add(1);
    if (connected) {
        waitingForController = false;
        applyConnectionPriority(true);
        requestStateResend();
    } else if (initialized && wasReady) {
        // Initial session negotiation is not the loss of an established
        // controller. Do not queue a late standby that overrides startup mode.
        pluginManager->trigger("controller:bluetooth:disconnect");
        waitingForController = true;
        postCommand(CtrlCmd::CHANGE_MODE, MODE_STANDBY);
    }
}

void Controller::onSystemInfo(const char *hardware, const char *version, uint32_t protocolVersion, bool dimming, bool pressure,
                              bool ledControl, bool tof, bool dualBoiler, bool scale, std::vector<uint32_t> addons) {
    const bool mismatch = protocolVersion != gm_proto::PROTOCOL_VERSION;
    systemInfo = SystemInfo{.hardware = String(hardware),
                            .version = String(version),
                            .capabilities =
                                SystemCapabilities{
                                    .dimming = dimming,
                                    .pressure = pressure,
                                    .ledControl = ledControl,
                                    .tof = tof,
                                    .dualBoiler = dualBoiler,
                                    .scale = scale,
                                    .addons = addons,
                                },
                            .protocolVersion = protocolVersion,
                            .protocolMismatch = mismatch};
#ifdef GAGGIMATE_DISABLE_HARDWARE_SCALE
    hardwareScalePresent = false;
#else
    hardwareScalePresent = scale;
#endif
    ESP_LOGI(LOG_TAG, "System info: %s %s (proto=%u local=%u dm=%d ps=%d led=%d tof=%d scale=%d)", hardware, version,
             protocolVersion, gm_proto::PROTOCOL_VERSION, dimming, pressure, ledControl, tof, scale);
    systemInfo.capabilities.hwScale = systemInfo.capabilities.hasAddon(ADDON_HW_SCALE);
    if (mismatch) {
        ESP_LOGW(LOG_TAG, "Protocol version mismatch: controller=%u display=%u -- control inhibited, OTA only", protocolVersion,
                 gm_proto::PROTOCOL_VERSION);
        pluginManager->trigger("controller:protocol:mismatch", "value", static_cast<int>(protocolVersion));
    } else {
        setPressureScale();
        setMachineHardware();
        setScaleFactors();
        setHeaterSettings();
        setPumpModelCoeffs();
        configResendUntil = millis() + CONFIG_RESEND_WINDOW_MS;
        lastConfigResend = millis();
        settleResendAt = millis() + STATE_SETTLE_RESEND_MS;
#ifndef GAGGIMATE_DISABLE_HARDWARE_SCALE
        if (scale) {
            comms.sendScaleCalibration(settings.getScaleCalibration1(), settings.getScaleCalibration2(), settings.getScaleOffset1(),
                                       settings.getScaleOffset2());
        }
#endif
    }
#ifdef GAGGIMATE_DISABLE_HARDWARE_SCALE
    systemInfo.capabilities.scale = false;
#endif

    if (!loaded) {
        loaded = true;
        if (!mismatch && settings.getStartupMode() == MODE_STANDBY)
            activateStandby();
        setMode(settings.getStartupMode());
        pluginManager->trigger("controller:ready");
    }
    // Publish readiness only after mode/configuration are applied. INFO can
    // arrive after a peer reset without a visible UART disconnect.
    controlRevision.fetch_add(1);
    infoApplied.store(!mismatch);
    pluginManager->trigger("controller:bluetooth:connect");
}

void Controller::onIncompatibleController(const String &infoJson) {
    waitingForController = false;

    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, infoJson);
    if (err) {
        ESP_LOGW(LOG_TAG, "Incompatible controller, no readable info (%s)", err.c_str());
        onSystemInfo("Legacy controller", "0.0.0", 0, false, false, false, false, false, false, {});
        return;
    }
    String hardware = doc["hw"].as<String>();
    String version = doc["v"].as<String>();
    if (hardware.isEmpty())
        hardware = "Legacy controller";
    if (version.isEmpty())
        version = "0.0.0";
    onSystemInfo(hardware.c_str(), version.c_str(), 0, doc["cp"]["dm"].as<bool>(), doc["cp"]["ps"].as<bool>(),
                 doc["cp"]["led"].as<bool>(), doc["cp"]["tof"].as<bool>(), false, false, {});
    systemInfo.capabilities.hwScale = doc["cp"]["hs"].as<bool>();
}

void Controller::setupWifi() {
    // Generate and persist a WPA2 AP password on first start
    if (settings.getWifiApPassword().isEmpty()) {
        settings.setWifiApPassword(generateShortID(DEFAULT_WIFI_AP_PASSWORD_LENGTH));
    }

    if (settings.getWifiSsid() != "" && settings.getWifiPassword() != "") {
        WiFi.setHostname(settings.getMdnsName().c_str());
        WiFi.mode(WIFI_STA);
        WiFi.setAutoReconnect(true);

        WiFi.onEvent(
            [this](WiFiEvent_t, WiFiEventInfo_t info) {
                const auto &g = info.got_ip.ip_info;
                const uint32_t ip = g.ip.addr;
                const uint32_t gw = g.gw.addr;
                ESP_LOGI(LOG_TAG, "STA got IP: %u.%u.%u.%u gw=%u.%u.%u.%u", (unsigned)(ip & 0xff), (unsigned)((ip >> 8) & 0xff),
                         (unsigned)((ip >> 16) & 0xff), (unsigned)((ip >> 24) & 0xff), (unsigned)(gw & 0xff),
                         (unsigned)((gw >> 8) & 0xff), (unsigned)((gw >> 16) & 0xff), (unsigned)((gw >> 24) & 0xff));
                wifiConnectedPending = true;
            },
            WiFiEvent_t::ARDUINO_EVENT_WIFI_STA_GOT_IP);
        WiFi.onEvent(
            [](WiFiEvent_t, WiFiEventInfo_t info) {
                const auto &c = info.wifi_sta_connected;
                ESP_LOGI(LOG_TAG, "STA connected: ssid=%.*s bssid=%02x:%02x:%02x:%02x:%02x:%02x ch=%u authmode=%u",
                         (int)c.ssid_len, c.ssid, c.bssid[0], c.bssid[1], c.bssid[2], c.bssid[3], c.bssid[4], c.bssid[5],
                         c.channel, c.authmode);
            },
            WiFiEvent_t::ARDUINO_EVENT_WIFI_STA_CONNECTED);
        WiFi.onEvent(
            [this](WiFiEvent_t, WiFiEventInfo_t info) {
                const auto &d = info.wifi_sta_disconnected;
                const char *name = WiFi.disconnectReasonName(static_cast<wifi_err_reason_t>(d.reason));
                ESP_LOGW(LOG_TAG, "STA disconnected: reason=%u (%s) bssid=%02x:%02x:%02x:%02x:%02x:%02x ssid=%.*s", d.reason,
                         name && *name ? name : "vendor/unknown", d.bssid[0], d.bssid[1], d.bssid[2], d.bssid[3], d.bssid[4],
                         d.bssid[5], (int)d.ssid_len, d.ssid);
                wifiDisconnectedPending = true;
            },
            WiFiEvent_t::ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
        WiFi.onEvent([this](WiFiEvent_t, WiFiEventInfo_t) {
                         ESP_LOGW(LOG_TAG, "STA lost IP");
                         wifiDisconnectedPending = true;
                     },
                     WiFiEvent_t::ARDUINO_EVENT_WIFI_STA_LOST_IP);
        WiFi.onEvent(
            [](WiFiEvent_t, WiFiEventInfo_t info) {
                ESP_LOGW(LOG_TAG, "STA authmode changed: %u -> %u", info.wifi_sta_authmode_change.old_mode,
                         info.wifi_sta_authmode_change.new_mode);
            },
            WiFiEvent_t::ARDUINO_EVENT_WIFI_STA_AUTHMODE_CHANGE);
        WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);
        WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);
        WiFi.begin(settings.getWifiSsid(), settings.getWifiPassword());
        WiFi.setTxPower(WIFI_POWER_19_5dBm);
        const unsigned long attemptedAt = millis();
        while (WiFi.status() != WL_CONNECTED && millis() - attemptedAt < WIFI_STARTUP_WAIT_MS) {
            delay(100);
        }
        if (WiFi.status() == WL_CONNECTED) {
            return;
        }
        ESP_LOGW(LOG_TAG, "No Wi-Fi address after %lu ms, starting setup hotspot while STA can retry", WIFI_STARTUP_WAIT_MS);
    }

    const String apPassword = settings.getWifiApPassword();
    // WPA2 requires >= 8 chars; fall back to an open AP if somehow shorter.
    const bool secured = apPassword.length() >= WIFI_AP_PASSWORD_MIN_LENGTH;
    // Keep the pending association or DHCP exchange. Let the STA watchdog
    // pace any further attempts so the radio can also serve the setup UI.
    WiFi.setAutoReconnect(false);
    if (!WiFi.mode(WIFI_AP_STA) || !WiFi.softAPConfig(WIFI_AP_IP, WIFI_AP_IP, WIFI_SUBNET_MASK) ||
        !WiFi.softAP(WIFI_AP_SSID, secured ? apPassword.c_str() : nullptr)) {
        ESP_LOGE(LOG_TAG, "Unable to start the Wi-Fi setup hotspot");
        return;
    }
    isApConnection = true;
    WiFi.setTxPower(WIFI_POWER_19_5dBm);
    // Credentials block so headless users can read the AP login from serial.
    ESP_LOGI(LOG_TAG, "========================================");
    ESP_LOGI(LOG_TAG, "  WiFi Access Point started");
    ESP_LOGI(LOG_TAG, "  SSID:     %s", WIFI_AP_SSID);
    if (secured) {
        ESP_LOGI(LOG_TAG, "  Password: %s", apPassword.c_str());
    } else {
        ESP_LOGI(LOG_TAG, "  Password: <open network>");
    }
    ESP_LOGI(LOG_TAG, "  Web UI:   http://%s/", WIFI_AP_IP.toString().c_str());
    ESP_LOGI(LOG_TAG, "========================================");
    pluginManager->trigger("controller:wifi:connect", "AP", 1);
}

void Controller::handleWifiEvents() {
    // STA retries can disconnect while the setup hotspot remains available.
    if (wifiDisconnectedPending.exchange(false) && !isApConnection) {
        pluginManager->trigger("controller:wifi:disconnect");
    }
    if (!wifiConnectedPending.exchange(false) || WiFi.status() != WL_CONNECTED) {
        return;
    }
    if (isApConnection) {
        if (!WiFi.mode(WIFI_STA)) {
            ESP_LOGE(LOG_TAG, "Unable to stop the setup hotspot after acquiring a Wi-Fi address");
            return;
        }
        isApConnection = false;
        WiFi.setAutoReconnect(true);
        ESP_LOGI(LOG_TAG, "Setup hotspot stopped after Wi-Fi recovered");
    }
    if (!wifiTimeConfigured) {
        configTzTime(resolve_timezone(settings.getTimezone()), NTP_SERVER);
        setenv("TZ", resolve_timezone(settings.getTimezone()), 1);
        tzset();
        sntp_set_sync_mode(SNTP_SYNC_MODE_SMOOTH);
        sntp_setservername(0, NTP_SERVER);
        sntp_init();
        wifiTimeConfigured = true;
    }
    pluginManager->trigger("controller:wifi:connect", "AP", 0);
}

void Controller::loop() {
    handleWifiEvents();

    warnings.loop();
    buttons.loop(millis());

    if (screenReady && !initialized) {
        connect();
    }

    if (initialized) {
        comms.loop(); // drive the comms send pump + retransmit
        std::lock_guard<std::recursive_mutex> guard(processMutex);
        // Stop + tare go out on the fast interval; the switch back starts only once the link is quiet (or after a cap).
        if (relaxPending && (comms.isIdle() || millis() - relaxRequestedAt > RELAX_TIMEOUT_MS)) {
            relaxPending = false;
            applyConnectionPriority();
        }
    }

    pluginManager->loop();

    unsigned long now = millis();

    // A config burst right after a reconnect can be lost in the unstable BLE window,
    // and a spurious ACK then stops the reliable layer retrying. Re-send until it lands.
    if (comms.isConnected() && infoApplied.load() && now < configResendUntil && (now - lastConfigResend) >= CONFIG_RESEND_INTERVAL_MS) {
        setPressureScale();
        // Retry the hardware handshake too: until accepted, the controller
        // deliberately ignores boiler commands. Matching ready settings are skipped.
        setMachineHardware();
        setHeaterSettings();
        setPumpModelCoeffs();
        lastConfigResend = now;
    }

    // Frames sent right after a connect can get lost, so re-send the full state once the link has settled.
    if (settleResendAt != 0 && now >= settleResendAt) {
        settleResendAt = 0;
        requestStateResend();
    }
    // A dropped frame, a reconnect or the settle timer asked for a full state re-send (control + plugin state such as LEDs).
    if (comms.isConnected() && stateResendPending.exchange(false)) {
        controlStateSent = false;
        pluginManager->trigger("controller:state:resend");
    }

    // If BLE scanning has been running for a while without finding the controller,
    // notify the UI so it can update the startup label accordingly.
    if (!waitingForController && initialized && !comms.isConnected() &&
        (now - connectStartTime) > CONTROLLER_WAITING_TIMEOUT_MS) {
        waitingForController = true;
        pluginManager->trigger("controller:bluetooth:waiting");
    }

    if (comms.isReadyForConnection() && comms.connectToServer()) {
        waitingForController = false;
    }
}

void Controller::loopLogic() {
#ifndef GAGGIMATE_DISABLE_HARDWARE_SCALE
    pollHardwareScaleBrewTare();
#endif
    if (isErrorState()) {
        loopControl();
        return;
    }

    // Check if steam is ready.
    if (mode == MODE_STEAM && !steamReady &&
        currentTemp.load(std::memory_order_relaxed) + 5.f > getTargetTemp()) {
        activate();
        steamReady = true;
    }

    // Process lifecycle under the lock (GM-147); events and NVS writes deferred past unlock.
    DeferredProcessEvents events;
    bool processEnded = false;
    std::optional<StorageCoordinator::ProcessLease> endedLease;
    double newBrewDelay = -1.0;
    double newGrindDelay = -1.0;
    {
        std::lock_guard<std::recursive_mutex> guard(processMutex);

        // Handle current process
        if (currentProcess != nullptr) {
            updateLastAction();
            if (currentProcess->getType() == MODE_BREW) {
                auto brewProcess = static_cast<BrewProcess *>(currentProcess);
                brewProcess->updatePressure(pressure.load(std::memory_order_relaxed));
                brewProcess->updateFlow(currentPumpFlow.load(std::memory_order_relaxed));
                brewProcess->updateWaterPumped(rawWaterPumped.load(std::memory_order_relaxed));
                currentWaterPumped.store(brewProcess->getTotalPumped(), std::memory_order_relaxed);
            }
            currentProcess->progress();
            if (!isActiveLocked()) {
                processEnded = deactivateLocked(events);
                if (processEnded && processStorageLease.has_value()) {
                    endedLease.emplace(std::move(*processStorageLease));
                    processStorageLease.reset();
                }
            }
        }

        // Handle last process - Calculate auto delay
        if (lastProcess != nullptr && !lastProcess->isComplete()) {
            lastProcess->progress();
        }
        if (lastProcess != nullptr && lastProcess->isComplete() && !processCompleted && settings.isDelayAdjust()) {
            processCompleted = true;
            if (lastProcess->getType() == MODE_BREW) {
                if (auto *brewProcess = static_cast<BrewProcess *>(lastProcess);
                    brewProcess->target == ProcessTarget::VOLUMETRIC) {
                    if (PredictiveDelayPolicy::supportsPostStopLearning(lastVolumetricSource)) {
                        newBrewDelay = brewProcess->getNewDelayTime();
                    }
                }
            } else if (lastProcess->getType() == MODE_GRIND) {
                if (auto *grindProcess = static_cast<GrindProcess *>(lastProcess);
                    grindProcess->target == ProcessTarget::VOLUMETRIC) {
                    newGrindDelay = grindProcess->getNewDelayTime();
                }
            }
        }
    }
    if (processEnded) {
        loopControl(true);
        applyConnectionPriority();
        endedLease.reset();
    }
    dispatchEvents(events);
    if (newBrewDelay >= 0) {
        settings.setBrewDelay(newBrewDelay);
    }
    if (newGrindDelay >= 0) {
        settings.setGrindDelay(newGrindDelay);
    }

    unsigned long now = millis();
    if (grindActiveUntil != 0 && now > grindActiveUntil)
        deactivateGrind();
    if (mode != MODE_STANDBY && settings.getStandbyTimeout() > 0 && now > lastAction + settings.getStandbyTimeout())
        activateStandby();

    loopControl();
}

void Controller::loopControl(bool urgent) {
    if (initialized) {
        unsigned long now = millis();

        // Keepalive: updateControl() only sends control deltas now, so a steady-state
        // session would otherwise go silent. A periodic ping keeps the controller's
        // connection watchdog fed (sent in all states, including error). Skip it for
        // an incompatible controller -- it can't parse the frame anyway.
        if (comms.isConnected() && !systemInfo.protocolMismatch && now - lastPing >= PING_INTERVAL) {
            comms.sendPing();
            lastPing = now;
        }

        updateControl(urgent);
    }
}

bool Controller::isUpdating() const { return updating; }

bool Controller::isAutotuning() const { return autotuning; }

bool Controller::isReady() const {
    return !isUpdating() && !isErrorState() && !isAutotuning() && comms.isConnected() && infoApplied.load() &&
           !systemInfo.protocolMismatch && isMachineHardwareReady();
}

ScaleAvailability Controller::scaleAvailability() const {
    ScaleAvailability a;
    a.bluetoothConnected = isBluetoothScaleHealthy();
    a.brewBluetoothConnected = isBluetoothScaleHealthy(ScaleRole::BREW);
    a.grindBluetoothConnected = isBluetoothScaleHealthy(ScaleRole::GRIND);
    a.hardwarePresent = isHardwareScaleHealthy();
    a.predictiveAvailable = true;
#ifdef GAGGIMATE_DISABLE_HARDWARE_SCALE
    a.hardwareCapable = false;
#else
    // The hardware scale physically lives on the STM32 controller; capability is
    // advertised in its INFO payload (false for BLE-connected controllers).
    a.hardwareCapable = (systemInfo.capabilities.scale || systemInfo.capabilities.hwScale);
#endif
    return a;
}

const char *systemStateKey(SystemState state) {
    static const char *const KEYS[] = {"starting", "waiting", "ready", "updating", "autotuning", "mismatch", "error"};
    return KEYS[state];
}

SystemState Controller::getSystemState() const {
    if (isUpdating())
        return SYSTEM_UPDATING;
    if (isAutotuning())
        return SYSTEM_AUTOTUNING;
    if (systemInfo.protocolMismatch)
        return SYSTEM_PROTOCOL_MISMATCH;
    if (isErrorState())
        return SYSTEM_ERROR;
    if (!comms.isConnected())
        return loaded || waitingForController ? SYSTEM_WAITING_CONTROLLER : SYSTEM_STARTING; // lost vs never had it
    return infoApplied.load() && isMachineHardwareReady() ? SYSTEM_READY : SYSTEM_WAITING_CONTROLLER;
}

String Controller::getSystemStateMessage() const {
    switch (getSystemState()) {
    case SYSTEM_UPDATING:
        return "Updating...";
    case SYSTEM_AUTOTUNING:
        return "Autotuning...";
    case SYSTEM_PROTOCOL_MISMATCH:
        return systemInfo.protocolVersion > gm_proto::PROTOCOL_VERSION ? "Version mismatch, update display"
                                                                       : "Version mismatch, update controller";
    case SYSTEM_ERROR:
        return error == ERROR_CODE_RUNAWAY ? "Temperature error, restart..." : "Unknown error";
    case SYSTEM_WAITING_CONTROLLER:
        return "Waiting for controller...";
    case SYSTEM_STARTING:
        return "Starting...";
    default:
        return "";
    }
}

bool Controller::isVolumetricAvailable() const {
    return ScaleSourceResolver::brewVolumetricAvailable(settings.getScaleSource(), scaleAvailability());
}

bool Controller::isGrindVolumetricAvailable() const {
    return ScaleSourceResolver::grindVolumetricAvailable(scaleAvailability());
}

#ifndef GAGGIMATE_DISABLE_HARDWARE_SCALE
bool Controller::isHardwareScaleSampleHealthy(const ScaleSample &sample) const {
    static constexpr uint16_t BLOCKING_HEALTH =
        SCALE_HEALTH_NOT_CALIBRATED | SCALE_HEALTH_STALE | SCALE_HEALTH_TARE_FAILED | SCALE_HEALTH_SAT_CH1 |
        SCALE_HEALTH_SAT_CH2 | SCALE_HEALTH_TARING | SCALE_HEALTH_CALIBRATING;
    return hardwareScalePresent && std::isfinite(sample.weightG) && std::isfinite(sample.stddevG) &&
           std::fabs(sample.weightG) <= HARDWARE_SCALE_MAX_ABS_G && sample.stddevG <= HARDWARE_SCALE_MAX_STDDEV_G &&
           (sample.healthBits & BLOCKING_HEALTH) == 0;
}
#endif

void Controller::autotune(int testTime, int samples, int heaterWattage) {
    if (isActive() || !isReady()) {
        return;
    }
    if (mode != MODE_STANDBY) {
        activateStandby();
    }
    autotuning = true;
    comms.sendAutotune(testTime, samples, heaterWattage);
    pluginManager->trigger("controller:autotune:start");
}

void Controller::startProcess(Process *process) {
    StorageCoordinator::ProcessLease lease;
    {
        std::lock_guard<std::recursive_mutex> guard(processMutex);
        if (pendingProcessStorageLease.has_value()) {
            lease = std::move(*pendingProcessStorageLease);
            pendingProcessStorageLease.reset();
        }
    }
    if (!lease) {
        lease = StorageCoordinator::instance().acquireProcess();
    }
    if (!lease) {
        delete process;
        return;
    }

    DeferredProcessEvents events;
    {
        std::lock_guard<std::recursive_mutex> guard(processMutex);
        if (startProcessLocked(process, events)) {
            processStorageLease.emplace(std::move(lease));
        }
    }
    updateControl(); // queue the pump/valve command now instead of on the next logic cycle
    dispatchEvents(events);
}

bool Controller::startProcessLocked(Process *process, DeferredProcessEvents &events) {
    if (isActiveLocked() || !isReady()) {
        delete process;
        return false;
    }
    processCompleted = false;
    currentProcess = process;
    relaxPending = false;
    applyConnectionPriority(); // shot started -> tight BLE interval
    events.push_back({"controller:process:start"});
    updateLastAction();
    return true;
}

void Controller::dispatchEvents(const DeferredProcessEvents &events) {
    for (const auto &event : events) {
        if (event.utility >= 0) {
            pluginManager->trigger(event.id, "utility", event.utility);
        } else {
            pluginManager->trigger(event.id);
        }
    }
}

void Controller::applyConnectionPriority(bool force) {
    const bool lowLatency = currentProcess != nullptr;
    if (force || lowLatency != connLowLatency) {
        connLowLatency = lowLatency;
        comms.setLowLatency(lowLatency);
        const bool radioLink = comms.getLinkType() != LinkType::Uart;
        esp_coex_preference_set(lowLatency && radioLink ? ESP_COEX_PREFER_BT : ESP_COEX_PREFER_WIFI);
    }
}

void Controller::startBrewProcess() {
    if (mode != MODE_BREW) {
        return;
    }

    // Fire immediately before the process is created so plugins can pre-arm
    // shot capture. Hardware-scale tare is already complete when this helper is
    // called for hardware-scale brews.
    pluginManager->trigger("controller:brew:prestart");
    const double predictiveDelayMs = PredictiveDelayPolicy::brewDelayForSource(
        currentVolumetricSource, settings.getBrewDelay(), settings.getHardwareBrewDelay());
    startProcess(new BrewProcess(profileManager->getSelectedProfile(),
                                 profileManager->getSelectedProfile().isVolumetric() &&
                                         currentVolumetricSource != VolumetricMeasurementSource::INACTIVE
                                     ? ProcessTarget::VOLUMETRIC
                                     : ProcessTarget::TIME,
                                 predictiveDelayMs, rawWaterPumped.load(std::memory_order_relaxed)));

    bool startedBrew = false;
    bool startedUtility = false;
    int procType = -1;
    {
        std::lock_guard<std::recursive_mutex> guard(processMutex);
        Process *proc = currentProcess;
        startedBrew = proc != nullptr && proc->getType() == MODE_BREW;
        startedUtility = proc != nullptr && proc->isUtility();
        procType = proc != nullptr ? proc->getType() : -1;
    }
    ESP_LOGI(LOG_TAG, "startBrewProcess: procType=%d startedBrew=%d", procType, startedBrew);
    if (startedBrew) {
        Event startedEvent;
        startedEvent.id = "controller:brew:start";
        startedEvent.setInt("utility", startedUtility ? 1 : 0);
        if (!startedUtility) {
            const int historyId = std::max(1, settings.getHistoryIndex());
            startedEvent.setInt("history_id", historyId);
            if (historyId < std::numeric_limits<int>::max()) {
                settings.setHistoryIndex(historyId + 1);
            }
        }
        pluginManager->trigger(startedEvent);
    }
}

#ifndef GAGGIMATE_DISABLE_HARDWARE_SCALE
bool Controller::armHardwareScaleBrewTare() {
    const uint32_t requestId = brewTare.begin(millis());
    if (requestId == 0)
        return true;
    pluginManager->trigger("controller:brew:scale-tare:start");
    // Always request our own operation, including when a manual tare is active.
    // A busy result is a failure, never permission to reuse another tare.
    comms.scaleTare(requestId);
    return true;
}

void Controller::cancelHardwareScaleBrewTare(const char *reason) {
    if (!brewTare.cancel()) {
        return;
    }
    brewStartError.store(reason != nullptr ? reason : "tare_failed");
    currentVolumetricSource = VolumetricMeasurementSource::INACTIVE;
    std::optional<StorageCoordinator::ProcessLease> cancelledLease;
    {
        std::lock_guard<std::recursive_mutex> guard(processMutex);
        if (pendingProcessStorageLease.has_value()) {
            cancelledLease.emplace(std::move(*pendingProcessStorageLease));
            pendingProcessStorageLease.reset();
        }
    }

    ESP_LOGW(LOG_TAG, "Cancelled hardware-scale brew start: %s", reason != nullptr ? reason : "unknown");
    Event ev;
    ev.id = "controller:brew:scale-tare:failed";
    ev.setString("reason", reason != nullptr ? String(reason) : String("unknown"));
    pluginManager->trigger(ev);
    cancelledLease.reset();
}

void Controller::pollHardwareScaleBrewTare() {
    if (!brewTare.pending())
        return;
    if (!isReady()) {
        cancelHardwareScaleBrewTare("controller_not_ready");
        return;
    }
    if (mode != MODE_BREW || isActive()) {
        cancelHardwareScaleBrewTare("mode_changed");
        return;
    }
    switch (brewTare.outcome(millis())) {
    case BrewTareOperation::Outcome::SUCCEEDED:
        startBrewProcess();
        brewTare.cancel();
        break;
    case BrewTareOperation::Outcome::FAILED:
        cancelHardwareScaleBrewTare("tare_failed");
        break;
    case BrewTareOperation::Outcome::TIMED_OUT:
        cancelHardwareScaleBrewTare("tare_timeout");
        break;
    default:
        break;
    }
}
#endif

float Controller::getTargetTemp() const {
    std::lock_guard<std::recursive_mutex> guard(processMutex);
    Process *proc = currentProcess;
    if (proc != nullptr && proc->isActive()) {
        switch (proc->getType()) {
        case MODE_BREW:
            return static_cast<BrewProcess *>(proc)->getTemperature();
        case MODE_STEAM:
            return settings.getTargetSteamTemp();
        case MODE_WATER:
            return settings.getTargetWaterTemp();
        default:
            break;
        }
    }
    switch (mode) {
    case MODE_BREW:
    case MODE_GRIND:
        return profileManager->getSelectedProfile().temperature;
    case MODE_STEAM:
        return systemInfo.capabilities.dualBoiler ? profileManager->getSelectedProfile().temperature : settings.getTargetSteamTemp();
    case MODE_WATER:
        return settings.getTargetWaterTemp();
    default:
        return 0;
    }
}

float Controller::getTargetSteamTemp() const {
    if (brewHeaterTestActive)
        return 0.0f;
    if (mode != MODE_STANDBY && (!systemInfo.capabilities.dualBoiler || isSteamHeaterActive())) {
        return settings.getTargetSteamTemp();
    }
    return 0.0f;
}

UartDiagnostics Controller::getUartDiagnostics() const {
#ifdef GAGGIMATE_UART_COMMS
    return comms.getDiagnostics();
#else
    return {};
#endif
}

void Controller::setTargetTemp(float temperature) {
    pluginManager->trigger("boiler:targetTemperature:change", "value", temperature);
    switch (mode) {
    case MODE_BREW:
    case MODE_GRIND:
        profileManager->getSelectedProfile().temperature = temperature;
        break;
    case MODE_STEAM:
        settings.setTargetSteamTemp(static_cast<int>(temperature));
        break;
    case MODE_WATER:
        settings.setTargetWaterTemp(static_cast<int>(temperature));
        break;
    default:;
    }
    updateLastAction();
}

void Controller::setPressureScale(void) {
    if (systemInfo.capabilities.pressure) {
        comms.sendPressureScale(settings.getPressureScaling());
    }
}

void Controller::setMachineHardware() {
    if (!systemInfo.capabilities.dualBoiler || systemInfo.protocolMismatch)
        return;
    auto value = settings.getMachineHardware();
    if (hardwareSessionReady && !hardwareConfigurationError && appliedHardwareHash == machineHardwareHash(value))
        return;
    value.restart_if_required = true;
    comms.sendMachineHardware(value);
}

void Controller::setScaleFactors() {
    if (!systemInfo.capabilities.hwScale) {
        return;
    }

    const float scaleFactor1 = settings.getScaleFactor1();
    const float scaleFactor2 = settings.getScaleFactor2();

    if (!std::isfinite(scaleFactor1) || !std::isfinite(scaleFactor2) || std::abs(scaleFactor1) < 0.001f ||
        std::abs(scaleFactor2) < 0.001f) {
        ESP_LOGW(LOG_TAG, "Skipping invalid scale factors: %.3f, %.3f", scaleFactor1, scaleFactor2);
        return;
    }

    comms.sendScaleFactors(scaleFactor1, scaleFactor2, settings.getHardwareScaleSampleRateSps(),
                           settings.getHardwareScaleIdleAlpha(), settings.getHardwareScaleActiveAlpha());
}

void Controller::setPumpModelCoeffs(void) {
    if (systemInfo.capabilities.dimming) {
        // Default missing coeffs to NaN so a two-value "a,b" string keeps its
        // flow-measurement semantics (c,d NaN) on the controller side.
        float coeffs[4];
        parseFloatCsv(settings.getPumpModelCoeffs(), coeffs, 4, NAN);
        bool gearpumpEnabled = systemInfo.capabilities.hasAddon(7);
        // Slip is gear-pump only; send zeros otherwise so it stays a no-op.
        float slip[4] = {0.0f, 0.0f, 0.0f, 0.0f};
        if (gearpumpEnabled) {
            parseFloatCsv(settings.getPumpSlipCoeffs(), slip, 4, 0.0f);
        }
        comms.sendPumpSettings(coeffs[0], coeffs[1], coeffs[2], coeffs[3],
                               gearpumpEnabled ? settings.getCommutationGain() : DEFAULT_COMMUTATION_GAIN,
                               gearpumpEnabled ? settings.getConvergenceGain() : DEFAULT_CONVERGENCE_GAIN,
                               gearpumpEnabled ? settings.getIntegralGain() : DEFAULT_INTEGRAL_GAIN, settings.getMaxPumpPower(),
                               slip[0], slip[1], slip[2], slip[3]);
    }
}

void Controller::setHeaterSettings() {
    float pid[4];
    parseFloatCsv(settings.getPid(), pid, 4, 0.0f);
    float steamPid[3];
    parseFloatCsv(settings.getSteamPid(), steamPid, 3, 0.0f);
    comms.sendHeaterSettings(pid[0], pid[1], pid[2], pid[3], settings.isHeaterCoordinationEnabled(),
                             static_cast<uint32_t>(settings.getHeaterHandoverMs()), steamPid[0], steamPid[1], steamPid[2]);
}

int Controller::getTargetGrindDuration() const { return settings.getTargetGrindDuration(); }

void Controller::setTargetGrindDuration(int duration) {
    Event event = pluginManager->trigger("controller:grindDuration:change", "value", duration);
    settings.setTargetGrindDuration(event.getInt("value"));
    updateLastAction();
}

void Controller::setTargetGrindVolume(double volume) {
    Event event = pluginManager->trigger("controller:grindVolume:change", "value", static_cast<float>(volume));
    settings.setTargetGrindVolume(event.getFloat("value"));
    updateLastAction();
}

void Controller::raiseTemp() {
    float temp = getTargetTemp();
    temp = constrain(temp + 1.0f, MIN_TEMP, MAX_TEMP);
    setTargetTemp(temp);
}

void Controller::lowerTemp() {
    float temp = getTargetTemp();
    temp = constrain(temp - 1.0f, MIN_TEMP, MAX_TEMP);
    setTargetTemp(temp);
}

void Controller::raiseSteamTemp() {
    float temp = getTargetSteamTemp();
    temp = constrain(temp + 1.0f, MIN_TEMP, MAX_TEMP);
    settings.setTargetSteamTemp(static_cast<int>(temp));
    pluginManager->trigger("boiler:targetSteamTemperature:change", "value", temp);
}

void Controller::lowerSteamTemp() {
    float temp = getTargetSteamTemp();
    temp = constrain(temp - 1.0f, MIN_TEMP, MAX_TEMP);
    settings.setTargetSteamTemp(static_cast<int>(temp));
    pluginManager->trigger("boiler:targetSteamTemperature:change", "value", temp);
}

void Controller::raiseBrewTarget() {
    if (isVolumetricAvailable() && profileManager->getSelectedProfile().isVolumetric()) {
        profileManager->getSelectedProfile().adjustVolumetricTarget(1);
    } else {
        profileManager->getSelectedProfile().adjustDuration(1);
    }
    handleProfileUpdate();
}

void Controller::lowerBrewTarget() {
    if (isVolumetricAvailable() && profileManager->getSelectedProfile().isVolumetric()) {
        profileManager->getSelectedProfile().adjustVolumetricTarget(-1);
    } else {
        profileManager->getSelectedProfile().adjustDuration(-1);
    }
    handleProfileUpdate();
}

void Controller::raiseGrindTarget() {
    if (settings.isVolumetricTarget() && isGrindVolumetricAvailable()) {
        double newTarget = settings.getTargetGrindVolume() + 0.5;
        if (newTarget > BREW_MAX_VOLUMETRIC) {
            newTarget = BREW_MAX_VOLUMETRIC;
        }
        setTargetGrindVolume(newTarget);
    } else {
        int newDuration = getTargetGrindDuration() + 1000;
        if (newDuration > BREW_MAX_DURATION_MS) {
            newDuration = BREW_MAX_DURATION_MS;
        }
        setTargetGrindDuration(newDuration);
    }
}

void Controller::lowerGrindTarget() {
    if (settings.isVolumetricTarget() && isGrindVolumetricAvailable()) {
        double newTarget = settings.getTargetGrindVolume() - 0.5;
        if (newTarget < BREW_MIN_VOLUMETRIC) {
            newTarget = BREW_MIN_VOLUMETRIC;
        }
        setTargetGrindVolume(newTarget);
    } else {
        int newDuration = getTargetGrindDuration() - 1000;
        if (newDuration < BREW_MIN_DURATION_MS) {
            newDuration = BREW_MIN_DURATION_MS;
        }
        setTargetGrindDuration(newDuration);
    }
}

LiveBrewTargetApplyStatus Controller::applyLiveBrewTargetUpdate(const LiveBrewTargetUpdate &update) {
    std::lock_guard<std::recursive_mutex> guard(processMutex);
    Process *proc = currentProcess;
    if (proc == nullptr || proc->getType() != MODE_BREW || !proc->isActive()) {
        return LiveBrewTargetApplyStatus::NOT_ACTIVE_BREW;
    }

    auto *brewProcess = static_cast<BrewProcess *>(proc);
    if (!update.stopRequested && update.hasYieldStopTarget && brewProcess->target != ProcessTarget::VOLUMETRIC) {
        return LiveBrewTargetApplyStatus::YIELD_REQUIRES_VOLUMETRIC;
    }

    brewProcess->applyLiveTargetUpdate(update);
    return LiveBrewTargetApplyStatus::APPLIED;
}

LiveBrewTargetApplyStatus Controller::applyLeasedLiveBrewTarget(const LiveBrewLeaseCommand &cmd, bool forceShadowMode) {
    std::lock_guard<std::recursive_mutex> guard(processMutex);
    Process *proc = currentProcess;
    if (proc == nullptr || proc->getType() != MODE_BREW || !proc->isActive()) {
        return LiveBrewTargetApplyStatus::NOT_ACTIVE_BREW;
    }
    auto *brewProcess = static_cast<BrewProcess *>(proc);
    brewProcess->applyLeasedLiveTarget(cmd, millis(), forceShadowMode);
    return LiveBrewTargetApplyStatus::APPLIED;
}

void Controller::updateControl(bool urgent) {
    // Never drive a controller whose protocol version we don't match -- the
    // commands could be misinterpreted (OTA recovery still works; see onSystemInfo).
    if (!comms.isConnected() || !infoApplied.load() || !isMachineHardwareReady() || systemInfo.protocolMismatch) {
        return;
    }

    // Hold the process lock across the deref: deactivate()/clear() on other tasks
    // can delete the process mid-computation (GM-147). comms sends are queued
    // (pumped from comms.loop()), so no cross-task blocking happens under the lock.
    std::lock_guard<std::recursive_mutex> guard(processMutex);
    Process *proc = currentProcess;
    bool active = isActiveLocked();

    float targetTemp = getTargetTemp();
    if (targetTemp > .0f) {
        targetTemp = targetTemp + static_cast<float>(settings.getTemperatureOffset());
    }

    bool altRelayActive = false;
    if (active && proc->isAltRelayActive()) {
        if (proc->getType() == MODE_GRIND && settings.getAltRelayFunction() == ALT_RELAY_GRIND) {
            altRelayActive = true;
        }
    }

    // Build the per-component commands, then deliver boiler + pump + valve + alt
    // together in a single batched frame so the controller applies them as one
    // atomic update.
    BoilerCommand boiler;
    boiler.index = 0;
    boiler.setpoint = targetTemp;
    PumpCommand pump;
    pump.index = 0;
    RelayCommand relay; // index 0 = brew valve
    relay.index = 0;

    bool handled = false;
    if (active && systemInfo.capabilities.pressure) {
        if (proc->getType() == MODE_STEAM) {
            targetPressure = settings.getSteamPumpCutoff();
            targetFlow = proc->getPumpValue() * 0.1f;
            relay.open = false;
            pump.mode = PumpControlMode::Flow; // flow target, pressure as the limit
            pump.flow = targetFlow;
            pump.pressure = targetPressure;
            handled = true;
        } else if (proc->getType() == MODE_BREW) {
            auto *brewProcess = static_cast<BrewProcess *>(proc);
            if (brewProcess->isAdvancedPump()) {
                const bool pressureTarget = brewProcess->getPumpTarget() == PumpTarget::PUMP_TARGET_PRESSURE;
                relay.open = brewProcess->isRelayActive();
                pump.mode = pressureTarget ? PumpControlMode::Pressure : PumpControlMode::Flow;
                // Mushroom-valve machines lose the cracking pressure before the puck; command the sensor-side value
                pump.pressure = brewProcess->getPumpPressure();
                if (pump.pressure > 0.0f) {
                    pump.pressure += settings.getPressureOffset();
                }
                pump.flow = brewProcess->getPumpFlow();
                targetPressure = brewProcess->getPumpPressure();
                targetFlow = brewProcess->getPumpFlow();
                handled = true;
            }
        }
    }

    // Only send components that changed since the last update. The controller is
    // stateful and every message is acknowledged, so re-sending unchanged values
    // each cycle is unnecessary; a periodic ping (see loop()) keeps the watchdog
    // fed when nothing changes. controlStateSent is cleared to force a full resend.
    auto &batch = controlBatch;
    size_t count = 0;
    const uint32_t revision = controlRevision.load();
    const unsigned long now = millis();
    const bool wasSent = controlStateSent.exchange(true);
    const bool full = urgent || !wasSent || sentControlRevision != revision ||
                      now - lastFullControlSend >= CONTROL_REFRESH_MS;
    if (full || boiler != lastBoiler)
        batch[count++] = comms.buildBoilerControl(boiler.index, boiler.mode, boiler.setpoint);

    if (systemInfo.capabilities.dualBoiler) {
        float targetSteamTemp = getTargetSteamTemp();
        BoilerCommand boiler2;
        boiler2.index = 1;
        boiler2.setpoint = targetSteamTemp;
        RelayCommand refill; // index 2 = refill valve
        refill.index = 2;
        RelayCommand water; // index 3 = steam-pressure hot-water valve
        water.index = 3;

        // On dual-boiler machines, steam pressure supplies the hot water. Opening
        // the dedicated valve must not start the brew pump or create a PumpProcess.
        water.open = waterValveActive;

        const int steamRefillMode = settings.getSteamRefillMode();
        const bool steamLevelEnabled = settings.getSteamLevelEnabled();
        const uint32_t steamRefillPostClearMs = settings.getSteamRefillPostClearSeconds() * 1000u;
        if (steamRefillPostClear && millis() - steamRefillClearedAt >= steamRefillPostClearMs)
            steamRefillPostClear = false;
        if (steamRefillMode == 2) {
            refill.open = mode != MODE_STANDBY && steamLevelEnabled && isSteamRefillTankLevelOK() &&
                          (steamBoilerLow || steamRefillPostClear);
        } else if (steamRefillMode == 1 && steamLevelEnabled && !active && mode != MODE_STANDBY &&
                   (steamBoilerLow || steamRefillPostClear) && isSteamRefillTankLevelOK()) {
            targetPressure = 0.0f;
            targetFlow = 0.0f;
            relay.open = false;
            pump.mode = PumpControlMode::Power;
            pump.power = 100;
            refill.open = true;
            handled = true;
        }

        if (full || boiler2 != lastBoiler2)
            batch[count++] = comms.buildBoilerControl(boiler2.index, boiler2.mode, boiler2.setpoint);
        if (full || refill != lastRefill)
            batch[count++] = comms.buildRelayControl(refill.index, refill.open); // index 2 = refill relay
        if (full || water != lastWater)
            batch[count++] = comms.buildRelayControl(water.index, water.open); // index 3 = hot-water valve
        lastBoiler2 = boiler2;
        lastRefill = refill;
        lastWater = water;
    }

    if (!handled) {
        targetPressure = 0.0f;
        targetFlow = 0.0f;
        relay.open = active && proc->isRelayActive();
        pump.mode = PumpControlMode::Power;
        pump.power = active ? proc->getPumpValue() : 0;
    }

    if (full || pump != lastPump)
        batch[count++] = comms.buildPumpControl(pump.index, pump.mode, pump.power, pump.pressure, pump.flow);
    if (full || relay != lastRelay)
        batch[count++] = comms.buildRelayControl(relay.index, relay.open); // index 0 = brew valve
    if (full || altRelayActive != lastAlt)
        batch[count++] = comms.buildRelayControl(1, altRelayActive); // index 1 = alt relay

    if (count > 0) {
        if (urgent)
            comms.sendUrgentBatch(batch, count);
        else
            comms.sendBatch(batch, count);
    }

    lastBoiler = boiler;
    lastPump = pump;
    lastRelay = relay;
    lastAlt = altRelayActive;
    sentControlRevision = revision;
    if (full) lastFullControlSend = now;
}

void Controller::activate(bool ignoreWarnings) {
    brewStartError.store("");
    if (!isReady()) {
        brewStartError.store("controller_not_ready");
        return;
    }
    if (mode == MODE_BREW && profileManager->getSelectedProfile().phases.empty()) {
        ESP_LOGW(LOG_TAG, "Brew requested but profile id %s has no phases", profileManager->getSelectedProfile().id.c_str());
        return;
    }
    // An error-level warning turns the start into a confirmation request; the UIs answer with activate(true).
    if (mode == MODE_BREW && !ignoreWarnings && warnings.hasError()) {
        pluginManager->trigger("controller:brew:confirm");
        return;
    }
    const bool wasActive = isActive();
    ESP_LOGI(LOG_TAG, "activate entry: mode=%d isActive=%d src=%d volumetricAvailable=%d hwScalePresent=%d", mode, wasActive,
             settings.getScaleSource(), isVolumetricAvailable(), hardwareScalePresent);
    if (wasActive)
        return;
#ifndef GAGGIMATE_DISABLE_HARDWARE_SCALE
    if (brewTare.pending()) {
        ESP_LOGI(LOG_TAG, "Ignoring duplicate brew start while hardware scale tare is pending");
        return;
    }
#endif
    if (mode == MODE_BREW || mode == MODE_STEAM || mode == MODE_WATER) {
        auto lease = StorageCoordinator::instance().acquireProcess();
        if (!lease) {
            brewStartError.store("process_busy");
            return;
        }
        std::lock_guard<std::recursive_mutex> guard(processMutex);
        pendingProcessStorageLease.emplace(std::move(lease));
    }
    clear();
    // clear() already resets this under the process lock, but state in activate()
    // is the operative invariant for the rest of this function — keep it explicit.
    currentVolumetricSource = VolumetricMeasurementSource::INACTIVE;

    // Resolve which source this brew will use. Explicit selection wins when
    // available; otherwise fall back predictably (selected → hardware →
    // predictive) so a brew never blocks on an unavailable scale. Only an
    // explicit OFF (or a non-brew mode) leaves the source INACTIVE → timed brew.
    const int brewSrcSetting = settings.getScaleSource();
    VolumetricMeasurementSource resolved = VolumetricMeasurementSource::INACTIVE;
    if (mode == MODE_BREW) {
        resolved = ScaleSourceResolver::resolveBrewSource(brewSrcSetting, scaleAvailability());
    }

    // TARE resets the pump/pressure controller and predictive volumetric
    // estimator. It does not tare the HX711 hardware scale; hardware scale tare
    // is a separate scale command path. Always reset pump control at brew start
    // so hardware-scale brews do not inherit stale pressure-controller state.
    comms.tare();
    currentWaterPumped.store(0.0f, std::memory_order_relaxed);
    currentVolumetricSource = resolved;
    ESP_LOGI(LOG_TAG, "activate: mode=%d brewSrcSetting=%d resolvedSource=%d", mode, brewSrcSetting, static_cast<int>(resolved));

    switch (mode) {
    case MODE_BREW:
#ifndef GAGGIMATE_DISABLE_HARDWARE_SCALE
        // Utility profiles (e.g. [Utility] Descale, [Utility] Backflush) are
        // non-volumetric maintenance routines and are not recorded as shots;
        // never block starting them on a drip-tray hardware-scale tare.
        if (!profileManager->getSelectedProfile().utility &&
            resolved == VolumetricMeasurementSource::HARDWARE_SCALE && systemInfo.capabilities.scale &&
            armHardwareScaleBrewTare()) {
            return;
        }
#endif
        startBrewProcess();
        break;
    case MODE_STEAM:
        delay(200);
        startProcess(new SteamProcess(STEAM_SAFETY_DURATION_MS, settings.getSteamPumpPercentage()));
        break;
    case MODE_WATER:
        delay(200);
        startProcess(new PumpProcess());
        break;
    default:;
    }

    bool keepPendingLease = false;
#ifndef GAGGIMATE_DISABLE_HARDWARE_SCALE
    keepPendingLease = brewTare.pending();
#endif
    {
        std::lock_guard<std::recursive_mutex> guard(processMutex);
        if (currentProcess == nullptr && !keepPendingLease) {
            pendingProcessStorageLease.reset();
        }
    }
}

// A UI declined the brew confirmation; every UI showing it dismisses.
void Controller::cancelBrewConfirm() { pluginManager->trigger("controller:brew:confirm:cancel"); }

void Controller::deactivate() {
#ifndef GAGGIMATE_DISABLE_HARDWARE_SCALE
    if (brewTare.pending()) {
        cancelHardwareScaleBrewTare("deactivated");
        return;
    }
#endif
    DeferredProcessEvents events;
    bool processEnded = false;
    std::optional<StorageCoordinator::ProcessLease> endedLease;
    {
        std::lock_guard<std::recursive_mutex> guard(processMutex);
        processEnded = deactivateLocked(events);
        if (processEnded && processStorageLease.has_value()) {
            endedLease.emplace(std::move(*processStorageLease));
            processStorageLease.reset();
        }
    }
    if (!processEnded) {
        return;
    }

    // Drive the stopped process state to the controller before any brew-end
    // observer can serialize, persist, or transmit shot data. The urgent batch
    // supersedes any older in-flight control frame; the transport task handles
    // its acknowledgement and retransmission outside the physical shutdown path.
    loopControl(true);
    {
        std::lock_guard<std::recursive_mutex> guard(processMutex);
        if (currentProcess == nullptr) {
            relaxPending = true;
            relaxRequestedAt = millis();
        }
    }
    endedLease.reset();
    dispatchEvents(events);
}

bool Controller::deactivateLocked(DeferredProcessEvents &events) {
    if (currentProcess == nullptr) {
        return false;
    }
    delete lastProcess;
    lastProcess = currentProcess;
    lastVolumetricSource = currentVolumetricSource;
    currentProcess = nullptr;

    const int swappedType = lastProcess->getType();
    const bool brewWasUtility = lastProcess->isUtility();
    currentVolumetricSource = VolumetricMeasurementSource::INACTIVE;
    if (swappedType == MODE_BREW) {
        if (static_cast<BrewProcess *>(lastProcess)->interrupt()) {
            // Keep the stopped brew visible until dismissed, without learning a delay from it.
            processCompleted = true;
        }
        if (!brewWasUtility)
            flushPending = true;
        events.push_back({"controller:brew:end", brewWasUtility ? 1 : 0});
    } else if (swappedType == MODE_GRIND) {
        events.push_back({"controller:grind:end"});
    }
    events.push_back({"controller:process:end"});
    updateLastAction();
    return true;
}

void Controller::clear() {
#ifndef GAGGIMATE_DISABLE_HARDWARE_SCALE
    if (brewTare.pending()) {
        cancelHardwareScaleBrewTare("cleared");
    }
#endif
    DeferredProcessEvents events;
    {
        std::lock_guard<std::recursive_mutex> guard(processMutex);
        clearLocked(events);
    }
    dispatchEvents(events);
}

void Controller::clearLocked(DeferredProcessEvents &events) {
    processCompleted = true;
    if (lastProcess != nullptr && lastProcess->getType() == MODE_BREW) {
        events.push_back({"controller:brew:clear"});
    }
    delete lastProcess;
    lastProcess = nullptr;
    currentVolumetricSource = VolumetricMeasurementSource::INACTIVE;
    lastVolumetricSource = VolumetricMeasurementSource::INACTIVE;
}

void Controller::activateGrind() {
    if (isGrindActive())
        return;
    auto lease = StorageCoordinator::instance().acquireProcess();
    if (!lease)
        return;
    {
        std::lock_guard<std::recursive_mutex> guard(processMutex);
        pendingProcessStorageLease.emplace(std::move(lease));
    }
    clear();
    // Grind-by-weight can only use a movable Bluetooth scale. The hardware scale
    // is fixed in the brew path, and predictive pump-flow is meaningless while
    // grinding.
    VolumetricMeasurementSource resolved = ScaleSourceResolver::resolveGrindSource(scaleAvailability());
    if (settings.isVolumetricTarget() && resolved != VolumetricMeasurementSource::INACTIVE) {
        currentVolumetricSource = resolved;
        startProcess(new GrindProcess(ProcessTarget::VOLUMETRIC, 0, settings.getTargetGrindVolume(), settings.getGrindDelay()));
    } else {
        currentVolumetricSource = VolumetricMeasurementSource::INACTIVE;
        startProcess(
            new GrindProcess(ProcessTarget::TIME, settings.getTargetGrindDuration(), settings.getTargetGrindVolume(), 0.0));
    }
    pluginManager->trigger("controller:grind:start");
    {
        std::lock_guard<std::recursive_mutex> guard(processMutex);
        if (currentProcess == nullptr) {
            pendingProcessStorageLease.reset();
        }
    }
}

void Controller::deactivateGrind() {
    deactivate();
    clear();
}

void Controller::activateStandby() {
    setMode(MODE_STANDBY);
    deactivate();
}

void Controller::deactivateStandby() {
    deactivate();
    setMode(MODE_BREW);
}

bool Controller::isActive() const {
    std::lock_guard<std::recursive_mutex> guard(processMutex);
    return isActiveLocked();
}

bool Controller::isGrindActive() const {
    std::lock_guard<std::recursive_mutex> guard(processMutex);
    return currentProcess != nullptr && currentProcess->isActive() && currentProcess->getType() == MODE_GRIND;
}

bool Controller::isBrewActive() const {
    std::lock_guard<std::recursive_mutex> guard(processMutex);
    return currentProcess != nullptr && currentProcess->isActive() && currentProcess->getType() == MODE_BREW;
}

int Controller::getMode() const { return mode; }

void Controller::setMode(int newMode) {
    if (systemInfo.capabilities.dualBoiler && (newMode == MODE_STEAM || newMode == MODE_WATER))
        newMode = MODE_BREW;
    if (newMode == MODE_STANDBY) {
        waterValveActive = false;
        waterButtonPressed = false;
    }
    Event modeEvent = pluginManager->trigger("controller:mode:change", "value", newMode);
    const int previousMode = mode;
    mode = modeEvent.getInt("value");
    if (systemInfo.capabilities.dualBoiler) {
        if (mode == MODE_STANDBY) {
            if (previousMode != MODE_STANDBY && settings.getDefaultSteamMode() == 2)
                settings.setPersistentSteamState(steamHeaterActive);
            steamHeaterActive = false;
        } else if (previousMode == MODE_STANDBY && mode == MODE_BREW) {
            const int steamMode = settings.getDefaultSteamMode();
            steamHeaterActive = steamMode == 1 || (steamMode == 2 && settings.getPersistentSteamState());
        }
    }
    if (mode == MODE_BREW && previousMode != MODE_BREW)
        flushPending = true; // entering brew mode, including wake-up from standby
    steamReady = false;

    updateLastAction();
    setTargetTemp(getTargetTemp());
    setHeaterSettings();
}

void Controller::onTempRead(float temperature) {
    float temp = temperature - static_cast<float>(settings.getTemperatureOffset());
    Event event = pluginManager->trigger("boiler:currentTemperature:change", "value", temp);
    currentTemp.store(event.getFloat("value"), std::memory_order_relaxed);
}

void Controller::onPressureRead(float pressure) {
    float p = pressure;
    // Only a running brew opens the grouphead valve, so only then does the mushroom valve eat its cracking pressure
    if (isBrewActive())
        p = std::max(0.0f, p - settings.getPressureOffset());
    Event event = pluginManager->trigger("boiler:pressure:change", "value", p);
    this->pressure = event.getFloat("value");
}

void Controller::updateLastAction() { lastAction = millis(); }

void Controller::onOTAUpdate() {
    activateStandby();
    updating = true;
}

void Controller::onProfileSave() const { profileManager->saveProfile(profileManager->getSelectedProfile()); }

void Controller::onProfileSaveAsNew() {
    Profile &profile = profileManager->getSelectedProfile();
    profile.label = "Copy of " + profileManager->getSelectedProfile().label;
    profile.id = generateShortID();
    settings.setSelectedProfile(profile.id);
    profileManager->saveProfile(profileManager->getSelectedProfile());
    profileManager->addFavoritedProfile(profile.id);
}

void Controller::onVolumetricMeasurement(double measurement, VolumetricMeasurementSource source) {
#ifdef GAGGIMATE_DISABLE_HARDWARE_SCALE
    if (source == VolumetricMeasurementSource::HARDWARE_SCALE) {
        return;
    }
#endif
    const __FlashStringHelper *eventName = F("controller:volumetric-measurement:bluetooth:change");
    if (source == VolumetricMeasurementSource::BLUETOOTH) {
        lastBluetoothMeasurement.store(millis());
    } else if (source == VolumetricMeasurementSource::HARDWARE) {
        lastHardwareMeasurement.store(millis());
    }
    if (source == VolumetricMeasurementSource::FLOW_ESTIMATION) {
        currentCoffeeVolume = static_cast<float>(measurement);
        eventName = F("controller:volumetric-measurement:estimation:change");
    } else if (source == VolumetricMeasurementSource::HARDWARE_SCALE) {
        eventName = F("controller:volumetric-measurement:hardware:change");
    }
    pluginManager->trigger(eventName, "value", static_cast<float>(measurement));
    if (source == getEffectiveScaleSource())
        pluginManager->trigger("controller:volumetric-measurement:active:change", "value", static_cast<float>(measurement));

    // This callback fires from the NimBLE task on core 0; deactivate()/clear() on
    // other tasks can delete the processes, so hold the lock across the deref (GM-147).
    std::lock_guard<std::recursive_mutex> guard(processMutex);
    Process *proc = currentProcess;
    Process *last = lastProcess;
    bool consumed = false;
    if (proc != nullptr && currentVolumetricSource == source) {
        proc->updateVolume(measurement);
        consumed = true;
    }
    if (last != nullptr && lastVolumetricSource == source && PredictiveDelayPolicy::supportsPostStopLearning(source) &&
        !last->isComplete()) {
        last->updateVolume(measurement);
        consumed = true;
    }
    if (!consumed) {
        ESP_LOGD(LOG_TAG, "Ignoring volumetric measurement, source does not match an eligible process");
    }
}

#ifndef GAGGIMATE_DISABLE_HARDWARE_SCALE
void Controller::scaleTare() {
    if (!isReady() || isBrewStartPending() || isActive())
        return;
    comms.scaleTare();
}

void Controller::sendScaleCalibration(float c1, float c2) {
    comms.sendScaleCalibration(c1, c2, settings.getScaleOffset1(), settings.getScaleOffset2());
}

void Controller::onHardwareScaleSample(const ScaleSample &sample) {
    ScaleSample stored = sample;
    if (scaleSampleMutex && xSemaphoreTake(scaleSampleMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        if (stored.sampleSeq == 0) {
            stored.sampleSeq = lastScaleSample.sampleSeq + 1;
        }
        lastScaleSample = stored;
        xSemaphoreGive(scaleSampleMutex);
    }

    const float eventWeight = std::isfinite(stored.weightG) ? stored.weightG : 0.0f;
    pluginManager->trigger("controller:scale:sample", "value", eventWeight);
    pluginManager->trigger("controller:weight:change", "value", eventWeight);
}

ScaleSample Controller::getScaleSample() const {
    ScaleSample s{};
    if (scaleSampleMutex && xSemaphoreTake(scaleSampleMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        s = lastScaleSample;
        xSemaphoreGive(scaleSampleMutex);
    }
    return s;
}
#endif

VolumetricMeasurementSource Controller::getPreferredScaleSource() const {
    const String preferred = settings.getPreferredScaleSource();
    if (preferred == "hardware") {
        return VolumetricMeasurementSource::HARDWARE;
    }
    if (preferred == "bluetooth") {
        return VolumetricMeasurementSource::BLUETOOTH;
    }
    return VolumetricMeasurementSource::FLOW_ESTIMATION;
}

VolumetricMeasurementSource Controller::getActiveScaleSource() const {
    return getMode() == MODE_GRIND ? getResolvedGrindSource() : getResolvedBrewSource();
}

VolumetricMeasurementSource Controller::getEffectiveScaleSource() const {
    VolumetricMeasurementSource processSource;
    {
        std::lock_guard<std::recursive_mutex> guard(processMutex);
        processSource = currentVolumetricSource;
    }
    return processSource != VolumetricMeasurementSource::INACTIVE ? processSource : getActiveScaleSource();
}

VolumetricMeasurementSource Controller::getGrindScaleSource() const {
    return isBluetoothScaleHealthy() ? VolumetricMeasurementSource::BLUETOOTH : VolumetricMeasurementSource::INACTIVE;
}

bool Controller::isScaleSourceHealthy(VolumetricMeasurementSource source) const {
    if (source == VolumetricMeasurementSource::HARDWARE) {
        return isHardwareScaleHealthy();
    }
    if (source == VolumetricMeasurementSource::BLUETOOTH) {
        return isBluetoothScaleHealthy();
    }
    return false;
}

String Controller::getActiveScaleSourceName() const {
    const auto source = getEffectiveScaleSource();
    if (source == VolumetricMeasurementSource::HARDWARE) {
        return "hardware";
    }
    if (source == VolumetricMeasurementSource::BLUETOOTH) {
        return "bluetooth";
    }
    if (source == VolumetricMeasurementSource::FLOW_ESTIMATION) {
        return "estimation";
    }
    return "inactive";
}

bool Controller::isHardwareScaleHealthy() const {
#ifdef GAGGIMATE_DISABLE_HARDWARE_SCALE
    return false;
#else
    if (systemInfo.capabilities.scale)
        return isHardwareScaleSampleHealthy(getScaleSample());
    const auto last = lastHardwareMeasurement.load();
    return systemInfo.capabilities.hwScale && last != 0 && millis() - last < HARDWARE_GRACE_PERIOD_MS;
#endif
}

bool Controller::isBluetoothScaleHealthy() const {
    // BLE is usable for weight-based routines only while it is actively
    // publishing measurements; a stale connected scale should fall back.
    const unsigned long now = millis();
    return BLEScales.isConnected() && lastBluetoothMeasurement != 0 &&
           now - lastBluetoothMeasurement <= BLUETOOTH_MEASUREMENT_GRACE_MS;
}

bool Controller::isBluetoothScaleHealthy(ScaleRole role) const {
    const unsigned long now = millis();
    const unsigned long lastMeasurement =
        role == ScaleRole::BREW ? lastBrewBluetoothMeasurement : lastGrindBluetoothMeasurement;
    return BLEScales.isConnected(role) && lastMeasurement != 0 &&
           now - lastMeasurement <= BLUETOOTH_MEASUREMENT_GRACE_MS;
}

void Controller::noteBluetoothScaleMeasurement(ScaleRole role) {
    const unsigned long now = millis();
    lastBluetoothMeasurement = now;
    if (role == ScaleRole::BREW) {
        lastBrewBluetoothMeasurement = now;
    } else {
        lastGrindBluetoothMeasurement = now;
    }
}

void Controller::onFlush() {
    if (!isMachineHardwareReady())
        return;
#ifndef GAGGIMATE_DISABLE_HARDWARE_SCALE
    if (brewTare.pending()) {
        cancelHardwareScaleBrewTare("flush_started");
    }
#endif
    auto lease = StorageCoordinator::instance().acquireProcess();
    if (!lease) {
        return;
    }
    // Allocate outside the lock; reachable from the UI, AsyncTCP and BLE tasks (GM-147).
    const int duration = settings.getFlushDuration();
    Profile profile = FLUSH_PROFILE;
    profile.temperature = profileManager->getSelectedProfile().temperature;
    profile.phases[0].duration = duration > 0 ? duration : FLUSH_HOLD_MAX_DURATION_S; // 0 = hold, capped
    auto flush = std::make_unique<BrewProcess>(profile, ProcessTarget::TIME, settings.getBrewDelay(),
                                               rawWaterPumped.load(std::memory_order_relaxed));
    flush->holdPhase = duration == 0; // pump phase ends on onFlushRelease(), the drain phase still runs
    DeferredProcessEvents events;
    {
        std::lock_guard<std::recursive_mutex> guard(processMutex);
        if (isActiveLocked()) {
            return;
        }
        clearLocked(events);
        if (startProcessLocked(flush.release(), events)) {
            flushPending = false;
            processStorageLease.emplace(std::move(lease));
            events.push_back({"controller:brew:start", 1});
        }
    }
    updateControl(); // same immediate send as startProcess()
    dispatchEvents(events);
}

// Every hold-to-flush source (physical button, touch, web) funnels its release through here.
void Controller::onFlushRelease() {
    std::lock_guard<std::recursive_mutex> guard(processMutex);
    if (currentProcess != nullptr && currentProcess->getType() == MODE_BREW) {
        static_cast<BrewProcess *>(currentProcess)->release();
    }
}

void Controller::onVolumetricDelete() {
    if (profileManager->getSelectedProfile().isVolumetric()) {
        profileManager->getSelectedProfile().removeVolumetricTarget();
    }
}

// A long press on a momentary button that starts a shot (brew or a profile) flushes instead.
static bool longPressFlushes(const String &behavior) {
    return behavior != "" && behavior != "none" && behavior != "steam" && behavior != "water" && behavior != "flush";
}

ButtonHandler::Config Controller::buttonConfig() const {
    ButtonHandler::Config cfg;
    cfg.momentary = settings.isMomentaryButtons();
    const bool holdFlush = settings.getFlushDuration() == 0;
    for (uint8_t i = 0; i < ButtonHandler::BUTTON_COUNT; i++) {
        const String behavior = settings.getButtonBehavior(i);
        cfg.longPress[i] = cfg.momentary && longPressFlushes(behavior);
        cfg.clickOnPress[i] = holdFlush && behavior == "flush"; // a hold-to-flush has to start on press
    }
    // Only pay the combo window when the virtual third button does something
    const String third = settings.getButtonBehavior(ButtonHandler::COMBO_BUTTON);
    cfg.combo = third != "" && third != "none";
    return cfg;
}

void Controller::onButtonEvent(uint8_t index, ButtonHandler::Event event) {
    using Event = ButtonHandler::Event;
    const String behavior = settings.getButtonBehavior(index);
    ESP_LOGV(LOG_TAG, "Button %d event %d, behavior: %s", index, static_cast<int>(event), behavior.c_str());
    switch (event) {
    case Event::PRESS:
    case Event::CLICK:
        runButtonBehavior(behavior, true);
        break;
    case Event::RELEASE:
        runButtonBehavior(behavior, false);
        break;
    case Event::LONG_PRESS:
        handleFlushButton(true);
        break;
    case Event::LONG_PRESS_END:
        handleFlushButton(false);
        break;
    case Event::CLICK_END:
        if (behavior == "flush")
            onFlushRelease();
        else if (behavior == "water" && systemInfo.capabilities.dualBoiler)
            handleWaterButton(false);
        break;
    }
}

void Controller::runButtonBehavior(const String &behavior, bool pressed) {
    if (behavior == "" || behavior == "none") {
        return;
    }
    if (behavior == "brew") {
        handleBrewButton(pressed);
    } else if (behavior == "steam") {
        handleSteamButton(pressed);
    } else if (behavior == "water") {
        handleWaterButton(pressed);
    } else if (behavior == "flush") {
        handleFlushButton(pressed);
    } else {
        handleProfileButton(pressed, behavior); // anything else is a profile id
    }
}

void Controller::handleBrewButton(bool pressed) {
    if (!pressed) { // latching switch flipped off
        if (getMode() == MODE_BREW) {
            deactivate();
            clear();
        } else if (getMode() == MODE_WATER) {
            deactivate();
        }
        return;
    }
    switch (getMode()) {
    case MODE_STANDBY:
        deactivateStandby();
        break;
    case MODE_BREW:
        if (!isActive()) {
#ifndef GAGGIMATE_HEADLESS
            // Match the warning screen's Ignore action: a second momentary brew
            // switch activation confirms the brew with activate(true).
            if (settings.isMomentaryButtons() && ui != nullptr && ui->isBrewConfirmVisible()) {
                activate(true);
                break;
            }
#endif
            activate();
        } else if (settings.isMomentaryButtons()) { // second press stops the shot
            deactivate();
            clear();
        }
        break;
    case MODE_WATER:
        activate();
        break;
    case MODE_STEAM:
        deactivate();
        setMode(MODE_BREW);
        break;
    default:
        break;
    }
}

void Controller::handleControllerButton(uint8_t index, bool pressed) {
    buttons.setConfig(buttonConfig());
    buttons.onRawState(index, pressed, millis());
}

void Controller::handleSteamButton(bool pressed) {
    if (systemInfo.capabilities.dualBoiler) {
        if (pressed)
            toggleSteamHeater();
        return;
    }
    {
        std::lock_guard<std::recursive_mutex> guard(processMutex);
        Process *proc = currentProcess;
        if (proc != nullptr && proc->isActive() && proc->getType() == MODE_BREW) {
            ESP_LOGW(LOG_TAG, "Ignoring steam button state %d while brew process is active", pressed);
            return;
        }
    }
    if (pressed) {
        if (getMode() != MODE_STEAM) {
            setMode(MODE_STEAM);
        } else if (settings.isMomentaryButtons()) { // second press leaves steam mode
            deactivate();
            setMode(MODE_BREW);
        }
    } else if (getMode() == MODE_STEAM) {
        deactivate();
        setMode(MODE_BREW);
    }
    if (!settings.isMomentaryButtons()) {
        steamSwitchOn = pressed; // the "steam switch left on" warning only makes sense for a latching switch
    }
}

void Controller::handleWaterButton(bool pressed) {
    if (systemInfo.capabilities.dualBoiler) {
        if (getMode() == MODE_STANDBY) {
            waterButtonPressed = false;
            return;
        }

        if (pressed) {
            waterButtonPressed = true;
            return;
        }

        if (!waterButtonPressed) {
            return;
        }
        waterButtonPressed = false;
        waterValveActive = !waterValveActive;
        if (waterValveActive) {
            pluginManager->trigger("controller:waterValve:activate");
        } else {
            pluginManager->trigger("controller:waterValve:deactivate");
        }
        return;
    }

    if (pressed) {
        if (getMode() != MODE_WATER) {
            setMode(MODE_WATER);
        } else if (!isActive()) {
            activate();
        } else if (settings.isMomentaryButtons()) { // second press stops the water
            deactivate();
        }
    } else if (getMode() == MODE_WATER && isActive()) {
        deactivate();
    }
}

void Controller::handleFlushButton(bool pressed) {
    if (!pressed) {
        onFlushRelease(); // ends a hold-to-flush, otherwise nothing: a release must not cut a flush short
        return;
    }
    if (getMode() == MODE_STANDBY) {
        deactivateStandby();
    }
    if (getMode() != MODE_BREW && !isActive()) {
        setMode(MODE_BREW); // land in brew mode so the flush UI renders, never mid-process
    }
    onFlush(); // no-op while a process runs, so repeated presses don't queue
}

void Controller::handleProfileButton(bool pressed, const String &id) {
    if (!pressed) { // latching switch flipped off
        deactivate();
        clear();
        return;
    }
    if (getMode() == MODE_STANDBY) {
        deactivateStandby();
        return;
    }
    if (getMode() != MODE_BREW) {
        setMode(MODE_BREW);
    }
    if (isActive()) { // pressing again stops the running shot
        deactivate();
        clear();
        return;
    }
    std::vector<String> profileIds = profileManager->listProfiles();
    if (std::find(profileIds.begin(), profileIds.end(), id) != profileIds.end() && profileManager->selectProfile(id)) {
        activate();
    }
}

void Controller::handleProfileUpdate() {
    pluginManager->trigger("boiler:targetTemperature:change", "value", profileManager->getSelectedProfile().temperature);
    pluginManager->trigger("controller:targetDuration:change", "value", profileManager->getSelectedProfile().getTotalDuration());
    pluginManager->trigger("controller:targetVolume:change", "value", profileManager->getSelectedProfile().getTotalVolume());
}

void Controller::loopLogicTask(void *arg) {
    auto *controller = static_cast<Controller *>(arg);
    while (true) {
        esp_task_wdt_reset();
        controller->drainCommandQueue();
        controller->loopLogic();
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(controller->getMode() == MODE_STANDBY ? 1000 : PROGRESS_INTERVAL));
    }
}

void Controller::onSteamLevelRead(bool low) {
    if (!steamLevelKnown.load() || steamBoilerLow != low)
        ESP_LOGI("Controller", "Boiler water level: %s", low ? "low" : "OK");
    if (steamBoilerLow && !low) {
        steamRefillClearedAt = millis();
        steamRefillPostClear = true;
    }
    if (low)
        steamRefillPostClear = false;
    steamBoilerLow = low;
    steamLevelKnown = true;
}

void Controller::toggleSteamHeater() {
    if (!isSteamControlsAvailable() || !systemInfo.capabilities.dualBoiler || mode == MODE_STANDBY)
        return;
    steamHeaterActive = !steamHeaterActive;
    if (settings.getDefaultSteamMode() == 2)
        settings.setPersistentSteamState(steamHeaterActive);
    pluginManager->trigger(steamHeaterActive ? "boiler:steamHeater:activate" : "boiler:steamHeater:deactivate");
}

void Controller::toggleWaterValve() {
    if (!systemInfo.capabilities.dualBoiler || mode == MODE_STANDBY)
        return;
    handleWaterButton(true);
    handleWaterButton(false);
}
