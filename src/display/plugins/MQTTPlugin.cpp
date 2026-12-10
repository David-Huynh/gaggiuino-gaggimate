#include <display/core/RecipeConfirmation.h>
#include <display/plugins/autotuning/LifecycleReceipt.h>
#include <display/core/RecommendationContext.h>
#include "MQTTPlugin.h"
#include "../core/AutoTuning.h"
#include "../core/Controller.h"
#include "autotuning/AutoTuningJsonCodec.h"
#include "autotuning/AutoTuningPayloadMetadata.h"
#include "autotuning/AutoTuningTasteGoalJson.h"
#include <ArduinoJson.h>
#include <LittleFS.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <display/core/EpochTime.h>
#include <display/core/LiveBrewLease.h>
#include <display/core/ProfileManager.h>
#include <display/core/StorageCoordinator.h>
#include <display/core/process/BrewProcess.h>
#include <display/models/profile.h>
#include <display/util/AtomicFile.h>
#include <display/util/LittleFSUtil.h>
#include <display/util/PsramAllocator.h>
#include <esp_log.h>
#include <mbedtls/sha256.h>

static String lifecycleDigest(const String &topic, const String &message) {
    unsigned char digest[32];
    mbedtls_sha256_context context;
    mbedtls_sha256_init(&context);
    mbedtls_sha256_starts_ret(&context, 0);
    mbedtls_sha256_update_ret(&context, reinterpret_cast<const unsigned char *>(topic.c_str()), topic.length());
    const unsigned char newline = '\n';
    mbedtls_sha256_update_ret(&context, &newline, 1);
    mbedtls_sha256_update_ret(&context, reinterpret_cast<const unsigned char *>(message.c_str()), message.length());
    mbedtls_sha256_finish_ret(&context, digest);
    mbedtls_sha256_free(&context);
    char hex[65];
    for (size_t i = 0; i < 32; ++i) snprintf(hex + i * 2, 3, "%02x", digest[i]);
    return String(hex);
}

const String LOG_TAG = F("MQTTPlugin");

namespace {
struct MqttOutboxLock {
    SemaphoreHandle_t mutex;
    bool locked;
    explicit MqttOutboxLock(SemaphoreHandle_t value)
        : mutex(value), locked(value && xSemaphoreTakeRecursive(value, portMAX_DELAY) == pdTRUE) {}
    ~MqttOutboxLock() {
        if (locked) {
            xSemaphoreGiveRecursive(mutex);
        }
    }
};

constexpr const char *MQTT_OUTBOX_DIR = "/rlm";
constexpr size_t MAX_MQTT_OUTBOX_ITEMS = 64;
constexpr size_t MAX_MQTT_OUTBOX_BYTES = 512 * 1024;

} // namespace

static bool mqttJsonNumber(JsonVariantConst value) {
    return !value.is<bool>() &&
           (value.is<int>() || value.is<long>() || value.is<long long>() || value.is<float>() || value.is<double>());
}

static String mqttJsonString(JsonVariantConst value) {
    return value.is<const char *>() ? value.as<String>() : String("");
}

struct ActiveGrinderPosition {
    bool relativeAvailable = false;
    float relativeStep = 0.0f;
    std::optional<float> absoluteStep;
    std::optional<float> micronsPerStep;
    float directionSign = 1.0f;
    std::string calibrationMode;
    std::string adjustmentMode;
    std::string stepDirection = "higher_is_finer";
    std::string referenceLabel;
};

static bool closeEnough(float left, float right) {
    const float scale = std::max({1.0f, std::fabs(left), std::fabs(right)});
    return std::fabs(left - right) <= 0.001f * scale;
}

static bool loadActiveGrinderPosition(Settings const &settings, ActiveGrinderPosition &position) {
    const String activeContextId = settings.getRLGrinderContextId();
    if (activeContextId.isEmpty()) {
        return false;
    }
    JsonDocument contexts(&psramAllocator);
    if (deserializeJson(contexts, settings.getRLGrinderContextsJson()) || !contexts.is<JsonArrayConst>()) {
        return false;
    }
    JsonObjectConst active;
    for (JsonObjectConst context : contexts.as<JsonArrayConst>()) {
        if (context["id"].as<String>() == activeContextId) {
            active = context;
            break;
        }
    }
    if (active.isNull()) {
        return false;
    }
    if (mqttJsonNumber(active["current_absolute_step"]) && std::isfinite(active["current_absolute_step"].as<float>())) {
        position.absoluteStep = active["current_absolute_step"].as<float>();
    }
    if (position.absoluteStep.has_value() && mqttJsonNumber(active["absolute_reference_step"]) &&
        std::isfinite(active["absolute_reference_step"].as<float>())) {
        position.relativeStep = *position.absoluteStep - active["absolute_reference_step"].as<float>();
        position.relativeAvailable = true;
    } else if (mqttJsonNumber(active["current_relative_step"]) && std::isfinite(active["current_relative_step"].as<float>())) {
        position.relativeStep = active["current_relative_step"].as<float>();
        position.relativeAvailable = true;
    }
    if (mqttJsonNumber(active["microns_per_step"]) && std::isfinite(active["microns_per_step"].as<float>()) &&
        active["microns_per_step"].as<float>() > 0.0f) {
        position.micronsPerStep = active["microns_per_step"].as<float>();
    }
    position.calibrationMode = active["grinder_calibration_mode"].as<String>().c_str();
    position.adjustmentMode = active["grinder_adjustment_mode"].as<String>().c_str();
    position.stepDirection = active["step_direction"].as<String>() == "higher_is_coarser" ? "higher_is_coarser"
                                                                                           : "higher_is_finer";
    position.referenceLabel = active["reference_label"].as<String>().c_str();
    position.directionSign = position.stepDirection == "higher_is_coarser" ? -1.0f : 1.0f;
    return true;
}

static bool rebaseRecommendationGrindProjection(AutoTuning::Recommendation &recommendation, Settings const &settings,
                                                String &reason) {
    ActiveGrinderPosition position;
    if (!loadActiveGrinderPosition(settings, position) || !position.relativeAvailable) {
        reason = "active grinder position is unavailable";
        return false;
    }
    const float projectedRelativeStep = recommendation.projectedRelativeStepFromReference;
    const AutoTuning::RecipeDomain domain = settings.getRLRecipeDomain();
    if (!std::isfinite(projectedRelativeStep) || std::fabs(projectedRelativeStep) > domain.grindRadiusSteps) {
        reason = "recommended grind setting is outside the configured recipe domain";
        return false;
    }
    recommendation.grindDeltaStepsFromCurrent = projectedRelativeStep - position.relativeStep;
    recommendation.grinderCalibrationMode = position.calibrationMode;
    recommendation.grinderAdjustmentMode = position.adjustmentMode;
    recommendation.stepDirection = position.stepDirection;
    recommendation.referenceLabel = position.referenceLabel;
    recommendation.micronsPerStep = position.micronsPerStep;
    if (position.micronsPerStep.has_value()) {
        const float micronScale = *position.micronsPerStep * position.directionSign;
        recommendation.grindDeltaMicronsFromCurrent = recommendation.grindDeltaStepsFromCurrent * micronScale;
        recommendation.projectedRelativeMicronsFromReference = projectedRelativeStep * micronScale;
    }
    if (position.absoluteStep.has_value()) {
        const float absoluteReferenceStep = *position.absoluteStep - position.relativeStep;
        recommendation.currentAbsoluteStep = *position.absoluteStep;
        recommendation.absoluteReferenceStep = absoluteReferenceStep;
        recommendation.projectedAbsoluteStep = absoluteReferenceStep + projectedRelativeStep;
    } else {
        recommendation.currentAbsoluteStep.reset();
        recommendation.absoluteReferenceStep.reset();
        recommendation.projectedAbsoluteStep.reset();
    }
    reason = "";
    return true;
}

static bool validateAppliedRecommendationGrindProjection(AutoTuning::Recommendation const &recommendation,
                                                         Settings const &settings, String &reason) {
    ActiveGrinderPosition position;
    if (!loadActiveGrinderPosition(settings, position) || !position.relativeAvailable) {
        reason = "active grinder position is unavailable";
        return false;
    }
    if (!closeEnough(position.relativeStep, recommendation.projectedRelativeStepFromReference)) {
        reason = "accepted recommendation no longer matches the grinder position";
        return false;
    }
    if (recommendation.projectedAbsoluteStep.has_value() &&
        (!position.absoluteStep.has_value() || !closeEnough(*position.absoluteStep, *recommendation.projectedAbsoluteStep))) {
        reason = "accepted recommendation no longer matches the absolute grinder position";
        return false;
    }
    if (recommendation.absoluteReferenceStep.has_value() &&
        (!position.absoluteStep.has_value() ||
         !closeEnough(*position.absoluteStep - position.relativeStep, *recommendation.absoluteReferenceStep))) {
        reason = "accepted recommendation no longer matches the absolute grinder reference";
        return false;
    }
    reason = "";
    return true;
}

static void completeRecommendationAbsoluteProjection(AutoTuning::Recommendation &recommendation,
                                                     Settings const &settings, bool actionableStatus) {
    ActiveGrinderPosition position;
    if (!loadActiveGrinderPosition(settings, position) || !position.absoluteStep.has_value()) {
        return;
    }
    const float activeAbsoluteStep = *position.absoluteStep;
    const float currentAbsoluteStep = actionableStatus
                                          ? activeAbsoluteStep
                                          : activeAbsoluteStep - recommendation.grindDeltaStepsFromCurrent;
    const float projectedAbsoluteStep = actionableStatus
                                            ? activeAbsoluteStep + recommendation.grindDeltaStepsFromCurrent
                                            : activeAbsoluteStep;
    if (!recommendation.currentAbsoluteStep.has_value()) {
        recommendation.currentAbsoluteStep = currentAbsoluteStep;
    }
    if (!recommendation.projectedAbsoluteStep.has_value()) {
        recommendation.projectedAbsoluteStep = projectedAbsoluteStep;
    }
    if (!recommendation.absoluteReferenceStep.has_value() && position.relativeAvailable) {
        recommendation.absoluteReferenceStep = activeAbsoluteStep - position.relativeStep;
    }
}

static bool mqttJsonEpoch(JsonVariantConst value, EpochTime::Seconds &out) {
    if (value.is<bool>() || !value.is<std::int64_t>()) {
        return false;
    }
    out = value.as<std::int64_t>();
    return true;
}

static EpochTime::Seconds mqttJsonEpochOrZero(JsonVariantConst value) {
    EpochTime::Seconds parsed = 0;
    return mqttJsonEpoch(value, parsed) ? parsed : 0;
}

void MQTTPlugin::markConnected() {
    mqttWasConnected.store(true, std::memory_order_release);
    nextReconnectAttemptMs = 0;
    reconnectDelayMs = MQTT_RECONNECT_INITIAL_DELAY_MS;
}

void MQTTPlugin::markDisconnected() {
    if (mqttWasConnected.exchange(false, std::memory_order_acq_rel)) {
        ESP_LOGW(LOG_TAG.c_str(), "MQTT disconnected; reconnect will retry in background");
    }
    autoTuningSubscribed = false;
    if (reconnectDelayMs == 0) {
        reconnectDelayMs = MQTT_RECONNECT_INITIAL_DELAY_MS;
    }
}

bool MQTTPlugin::connectOnce() {
    ConnectionConfiguration configuration;
    {
        std::lock_guard<std::mutex> guard(connectionConfigMutex);
        configuration = connectionConfiguration;
    }
    const String ip = configuration.host;
    const int mqttPort = configuration.port;
    String clientId = "GaggiMate-" + machineTopicId();
    clientId.replace("_", "");
    const String mqttUser = configuration.user;
    const String mqttPassword = configuration.password;

    if (ip.isEmpty()) {
        ESP_LOGW(LOG_TAG.c_str(), "MQTT host is empty; skipping connection attempt");
        return false;
    }

    client.begin(ip.c_str(), mqttPort, net);
    client.setKeepAlive(10);
    ESP_LOGI(LOG_TAG.c_str(), "Connecting to %s:%d", ip.c_str(), mqttPort);
    if (!client.connect(clientId.c_str(), mqttUser.c_str(), mqttPassword.c_str())) {
        ESP_LOGW(LOG_TAG.c_str(), "MQTT connect failed: error=%d return_code=%d", static_cast<int>(client.lastError()),
                 static_cast<int>(client.returnCode()));
        return false;
    }

    ESP_LOGI(LOG_TAG.c_str(), "Successfully connected");
    return true;
}

bool MQTTPlugin::connect(Controller *controller) {
    if (!controller) {
        return false;
    }
    requestReconnect();
    return true;
}

void MQTTPlugin::requestReconnect() {
    if (!controller) {
        return;
    }
    Settings const &settings = controller->getSettings();
    ConnectionConfiguration next;
    next.autoTuning = offBoardCommunityUploadActive() ||
                      (settings.isRLAutoTuningEnabled() &&
                       settings.getRLAutoTuningProviderMode() == AutoTuning::PROVIDER_OFF_BOARD);
    next.legacyHomeAssistant = FeatureFlags::legacyHomeAssistantMqtt && settings.isHomeAssistant();
    next.host = settings.getHomeAssistantIP();
    next.port = settings.getHomeAssistantPort();
    next.user = settings.getHomeAssistantUser();
    next.password = settings.getHomeAssistantPassword();
    next.enabled = (next.autoTuning || next.legacyHomeAssistant) && !next.host.isEmpty() && next.port > 0 &&
                   next.port <= 65535;
    const bool connectionShouldBeEnabled = next.enabled;

    bool changed = false;
    TaskHandle_t taskToNotify = nullptr;
    {
        std::lock_guard<std::mutex> guard(connectionConfigMutex);
        changed = connectionConfiguration.enabled != next.enabled ||
                  connectionConfiguration.autoTuning != next.autoTuning ||
                  connectionConfiguration.legacyHomeAssistant != next.legacyHomeAssistant ||
                  connectionConfiguration.host != next.host || connectionConfiguration.port != next.port ||
                  connectionConfiguration.user != next.user || connectionConfiguration.password != next.password;
        if (changed) {
            connectionConfiguration = std::move(next);
        }
        // Lazily spawn the 10 KB MQTT worker only when an MQTT endpoint is actually enabled,
        // preserving 10 KB of internal DRAM when running purely with the on-board optimizer.
        if (connectionShouldBeEnabled && connectionTaskHandle == nullptr) {
            if (xTaskCreate(connectionWorkerTask, "MQTT worker", 10240, this, 1, &connectionTaskHandle) != pdPASS) {
                connectionTaskHandle = nullptr;
                ESP_LOGE(LOG_TAG.c_str(), "Unable to start MQTT worker task");
            }
        }
        taskToNotify = connectionTaskHandle;
    }
    if (changed) {
        connectionConfigRevision.fetch_add(1, std::memory_order_release);
    }
    connectionEnabled.store(connectionShouldBeEnabled, std::memory_order_release);
    if (taskToNotify != nullptr) {
        xTaskNotifyGive(taskToNotify);
    }
}

void MQTTPlugin::connectionWorkerTask(void *arg) {
    auto *plugin = static_cast<MQTTPlugin *>(arg);
    for (;;) {
        plugin->serviceWorker();
        const TickType_t wait = plugin->connected()
                                    ? pdMS_TO_TICKS(10)
                                    : (plugin->connectionEnabled.load(std::memory_order_acquire)
                                           ? pdMS_TO_TICKS(100)
                                           : portMAX_DELAY);
        ulTaskNotifyTake(pdTRUE, wait);
    }
}

void MQTTPlugin::refreshAutoTuningSubscriptions(ConnectionConfiguration const &configuration) {
    if (!client.connected()) {
        autoTuningSubscribed = false;
        return;
    }

    const String prefix = "gaggimate/" + machineTopicId();
    if (configuration.autoTuning && !autoTuningSubscribed) {
        const bool recommendation = client.subscribe(prefix + "/rl/recommendation", 1);
        const bool status = client.subscribe(prefix + "/rl/status", 1);
        const bool acknowledgement = client.subscribe(prefix + "/rl/shot/ack", 1);
        const bool lifecycle = client.subscribe(prefix + "/rl/lifecycle/ack", 1);
        const bool liveCommand = client.subscribe(prefix + "/rl/live/command", 0);
        autoTuningSubscribed = recommendation && status && acknowledgement && lifecycle && liveCommand;
    } else if (!configuration.autoTuning && autoTuningSubscribed) {
        client.unsubscribe(prefix + "/rl/recommendation");
        client.unsubscribe(prefix + "/rl/status");
        client.unsubscribe(prefix + "/rl/shot/ack");
        client.unsubscribe(prefix + "/rl/lifecycle/ack");
        client.unsubscribe(prefix + "/rl/live/command");
        autoTuningSubscribed = false;
    }
}

void MQTTPlugin::handleConnectionReady() {
    const uint32_t generation = connectionGeneration.load(std::memory_order_acquire);
    if (generation == handledConnectionGeneration || !mqttWasConnected.load(std::memory_order_acquire)) {
        return;
    }
    handledConnectionGeneration = generation;

    ConnectionConfiguration configuration;
    {
        std::lock_guard<std::mutex> guard(connectionConfigMutex);
        configuration = connectionConfiguration;
    }
#if GAGGIMATE_ENABLE_LEGACY_HOME_ASSISTANT_MQTT
    if (configuration.legacyHomeAssistant) {
        publishDiscovery(controller);
    }
#endif
    if (configuration.autoTuning) {
        publishOptimizerSettings();
        publishMachineState(controller->getMode() == MODE_STANDBY ? "standby" : "idle", true);
    }
}

void MQTTPlugin::serviceWorker() {
    ConnectionConfiguration configuration;
    const uint32_t revision = connectionConfigRevision.load(std::memory_order_acquire);
    {
        std::lock_guard<std::mutex> guard(connectionConfigMutex);
        configuration = connectionConfiguration;
    }

    if (revision != appliedConnectionConfigRevision) {
        appliedConnectionConfigRevision = revision;
        if (client.connected()) {
            client.disconnect();
        }
        markDisconnected();
        nextReconnectAttemptMs = 0;
        reconnectDelayMs = MQTT_RECONNECT_INITIAL_DELAY_MS;
    }

    if (!configuration.enabled || WiFi.status() != WL_CONNECTED) {
        if (client.connected()) {
            client.disconnect();
        }
        markDisconnected();
        nextReconnectAttemptMs = 0;
        return;
    }

    if (!client.connected()) {
        markDisconnected();
        const unsigned long now = millis();
        if (nextReconnectAttemptMs != 0 && static_cast<long>(now - nextReconnectAttemptMs) < 0) {
            return;
        }
        const unsigned long delayMs = reconnectDelayMs == 0 ? MQTT_RECONNECT_INITIAL_DELAY_MS : reconnectDelayMs;
        nextReconnectAttemptMs = now + delayMs;
        reconnectDelayMs = std::min(delayMs * 2, MQTT_RECONNECT_MAX_DELAY_MS);
        if (!connectOnce()) {
            return;
        }
        markConnected();
        refreshAutoTuningSubscriptions(configuration);
        connectionGeneration.fetch_add(1, std::memory_order_release);
    }

    const bool loopSucceeded = client.loop();
    if (!loopSucceeded || !client.connected()) {
        ESP_LOGW(LOG_TAG.c_str(), "MQTT loop failed: error=%d return_code=%d", static_cast<int>(client.lastError()),
                 static_cast<int>(client.returnCode()));
        markDisconnected();
        return;
    }
    refreshAutoTuningSubscriptions(configuration);
    if (publishLiveEvent())
        return;
    if (flushDurablePublishes())
        return;
    publishQueuedMessage();
}

#if GAGGIMATE_ENABLE_LEGACY_HOME_ASSISTANT_MQTT
void MQTTPlugin::publishDiscovery(Controller *controller) {
    if (!mqttWasConnected.load(std::memory_order_acquire) || !controller ||
        !controller->getSettings().isHomeAssistant())
        return;
    const Settings settings = controller->getSettings();
    const String haTopic = settings.getHomeAssistantTopic();
    String mac = machineTopicId();
    const char *cmac = mac.c_str();

    JsonDocument device(&psramAllocator);
    JsonDocument origin(&psramAllocator);
    JsonDocument components(&psramAllocator);

    device["ids"] = cmac;
    device["name"] = "GaggiMate";
    device["mf"] = "GaggiMate";
    device["mdl"] = "GaggiMate";
    device["sn"] = cmac;
    device["sw"] = controller->getSystemInfo().version;
    device["hw"] = controller->getSystemInfo().hardware;

    origin["name"] = "GaggiMate";
    origin["sw"] = controller->getSystemInfo().version;
    origin["url"] = "https://gaggimate.eu/";

    // Components information
    JsonDocument cmps(&psramAllocator);
    JsonDocument boilerTemperature(&psramAllocator);
    JsonDocument boilerTargetTemperature(&psramAllocator);
    JsonDocument mode(&psramAllocator);

    boilerTemperature["name"] = "Boiler Temperature";
    boilerTemperature["p"] = "sensor";
    boilerTemperature["device_class"] = "temperature";
    boilerTemperature["unit_of_measurement"] = "Â°C";
    boilerTemperature["value_template"] = "{{ value_json.temperature | round(2) }}";
    boilerTemperature["unique_id"] = "boiler0Tmp";
    boilerTemperature["state_topic"] = "gaggimate/" + String(cmac) + "/boilers/0/temperature";

    boilerTargetTemperature["name"] = "Boiler Target Temperature";
    boilerTargetTemperature["p"] = "sensor";
    boilerTargetTemperature["device_class"] = "temperature";
    boilerTargetTemperature["unit_of_measurement"] = "Â°C";
    boilerTargetTemperature["value_template"] = "{{ value_json.temperature | round(2) }}";
    boilerTargetTemperature["unique_id"] = "boiler0TargetTmp";
    boilerTargetTemperature["state_topic"] = "gaggimate/" + String(cmac) + "/boilers/0/targetTemperature";

    mode["name"] = "Mode";
    mode["p"] = "text";
    mode["device_class"] = "text";
    mode["value_template"] = "{{ value_json.mode_str }}";
    mode["unique_id"] = "mode";
    mode["state_topic"] = "gaggimate/" + String(cmac) + "/controller/mode";

    cmps["boiler"] = boilerTemperature;
    cmps["boiler_target"] = boilerTargetTemperature;
    cmps["mode"] = mode;

    // Prepare the payload for Home Assistant discovery
    JsonDocument payload(&psramAllocator);
    payload["dev"] = device;
    payload["o"] = origin;
    payload["cmps"] = cmps;
    payload["state_topic"] = "gaggimate/" + String(cmac) + "/state";
    payload["qos"] = 2;

    char publishTopic[80];
    snprintf(publishTopic, sizeof(publishTopic), "%s/device/%s/config", haTopic.c_str(), cmac);

    String payloadStr;
    serializeJson(payload, payloadStr);

    ESP_LOGD(LOG_TAG.c_str(), "Publishing discovery %s: %s", publishTopic, payloadStr.c_str());
    enqueuePublish(publishTopic, payloadStr, false, 0);
}
#endif

bool MQTTPlugin::publish(const std::string &topic, const std::string &message, const bool retained, const int qos,
                         const bool durable) {
    String mac = machineTopicId();
    const char *cmac = mac.c_str();
    char publishTopic[80];
    snprintf(publishTopic, sizeof(publishTopic), "gaggimate/%s/%s", cmac, topic.c_str());

    if (durable) {
        if (!enqueueDurablePublish(publishTopic, message.c_str(), retained, qos)) {
            ESP_LOGE(LOG_TAG.c_str(), "Unable to persist MQTT lifecycle event for %s", publishTopic);
            return false;
        }
        if (connectionTaskHandle) {
            xTaskNotifyGive(connectionTaskHandle);
        }
        return true;
    }
    return enqueuePublish(publishTopic, message.c_str(), retained, qos);
}

bool MQTTPlugin::enqueuePublish(const String &topic, const String &message, const bool retained, const int qos) {
    if (topic.isEmpty() || message.isEmpty()) {
        return false;
    }
    {
        std::lock_guard<std::mutex> guard(queueMutex);
        if (outboundMessages.size() >= MAX_OUTBOUND_MESSAGES) {
            return false;
        }
        outboundMessages.push_back(OutboundMessage{topic, message, retained, std::clamp(qos, 0, 2)});
    }
    if (connectionTaskHandle) {
        xTaskNotifyGive(connectionTaskHandle);
    }
    return true;
}

bool MQTTPlugin::publishNow(const String &topic, const String &message, const bool retained, const int qos) {
    if (!client.connected()) {
        return false;
    }
    ESP_LOGD(LOG_TAG.c_str(), "Publishing %s: %s", topic.c_str(), message.c_str());
    return client.publish(topic, message, retained, std::clamp(qos, 0, 2));
}

bool MQTTPlugin::enqueueDurablePublish(const String &topic, const String &message, const bool retained, const int qos) {
    auto flashLease = StorageCoordinator::instance().acquireFlash();
    MqttOutboxLock lock(outboxMutex);
    if (!lock.locked) {
        return false;
    }
    if (!LittleFSUtil::existsQuietly(MQTT_OUTBOX_DIR) && !LittleFS.mkdir(MQTT_OUTBOX_DIR)) {
        return false;
    }

    JsonDocument doc(&psramAllocator);
    doc["topic"] = topic;
    doc["message"] = message;
    doc["retained"] = retained;
    doc["qos"] = std::clamp(qos, 0, 2);
    doc["created_at"] = EpochTime::now();
    const size_t expected = measureJson(doc);

    unsigned long long nextSequence = 1;
    size_t queuedCount = 0;
    size_t queuedBytes = 0;
    File directory = LittleFS.open(MQTT_OUTBOX_DIR);
    if (directory && directory.isDirectory()) {
        File queued = directory.openNextFile();
        while (queued) {
            String name = queued.name();
            const bool regularFile = !queued.isDirectory();
            const size_t bytes = queued.size();
            queued.close();
            if (regularFile && (name.endsWith(".json") || name.endsWith(".rejected"))) {
                ++queuedCount;
                queuedBytes += bytes;
            }
            const int slash = name.lastIndexOf('/');
            if (slash >= 0) {
                name = name.substring(slash + 1);
            }
            const unsigned long long sequence = std::strtoull(name.c_str(), nullptr, 10);
            nextSequence = std::max(nextSequence, sequence + 1);
            queued = directory.openNextFile();
        }
        directory.close();
    }
    if (queuedCount >= MAX_MQTT_OUTBOX_ITEMS || queuedBytes + expected > MAX_MQTT_OUTBOX_BYTES) {
        ESP_LOGE(LOG_TAG.c_str(), "MQTT lifecycle outbox is full");
        return false;
    }
    char path[48];
    snprintf(path, sizeof(path), "%s/%020llu.json", MQTT_OUTBOX_DIR, nextSequence);
    const String tempPath = AtomicFile::temporaryPath(path);
    if (!LittleFSUtil::removeIfExists(tempPath)) {
        return false;
    }
    File file = LittleFS.open(tempPath, FILE_WRITE);
    if (!file) {
        return false;
    }
    const size_t written = serializeJson(doc, file);
    file.flush();
    file.close();
    JsonDocument verification(&psramAllocator);
    File verificationFile = LittleFS.open(tempPath, FILE_READ);
    const bool valid = verificationFile && !deserializeJson(verification, verificationFile) && verification.is<JsonObject>();
    verificationFile.close();
    if (written != expected || !valid || !AtomicFile::commit(path)) {
        LittleFSUtil::removeIfExists(tempPath);
        return false;
    }
    durablePublishPending.store(true, std::memory_order_release);
    return true;
}

void MQTTPlugin::recoverDurablePublishes() {
    auto flashLease = StorageCoordinator::instance().acquireFlash();
    MqttOutboxLock lock(outboxMutex);
    if (!lock.locked) {
        return;
    }
    File directory = LittleFS.open(MQTT_OUTBOX_DIR);
    if (!directory || !directory.isDirectory()) {
        durablePublishPending.store(false, std::memory_order_release);
        return;
    }
    bool pendingFound = false;
    File entry = directory.openNextFile();
    while (entry) {
        const String path = LittleFSUtil::pathFromEntry(MQTT_OUTBOX_DIR, entry.name());
        entry.close();
        if (path.endsWith(".json.tmp")) {
            File tempFile = LittleFS.open(path, FILE_READ);
            JsonDocument pendingDoc(&psramAllocator);
            const bool valid = tempFile && !deserializeJson(pendingDoc, tempFile) && pendingDoc.is<JsonObject>();
            tempFile.close();
            AtomicFile::recoverPending(path.substring(0, path.length() - 4), valid);
            pendingFound = pendingFound || valid;
        } else if (path.endsWith(".json.bak")) {
            const String finalPath = path.substring(0, path.length() - 4);
            if (LittleFSUtil::existsQuietly(finalPath)) {
                AtomicFile::discardBackup(finalPath);
            } else {
                AtomicFile::restoreBackup(finalPath);
                pendingFound = true;
            }
        } else if (path.endsWith(".json")) {
            pendingFound = true;
        }
        entry = directory.openNextFile();
    }
    directory.close();
    durablePublishPending.store(pendingFound, std::memory_order_release);
}

bool MQTTPlugin::flushDurablePublishes() {
    if (!mqttWasConnected.load(std::memory_order_acquire) ||
        !durablePublishPending.load(std::memory_order_acquire)) {
        return false;
    }
    const unsigned long nowMs = millis();
    {
        std::lock_guard<std::mutex> guard(queueMutex);
        if (!lifecycleReceipt && nextDurablePublishAttemptMs != 0 &&
            static_cast<long>(nowMs - nextDurablePublishAttemptMs) < 0) return false;
    }
    String selectedPath;
    String topic;
    String message;
    bool retained = false;
    int qos = 0;
    {
        auto flashLease = StorageCoordinator::instance().tryAcquireFlash();
        if (!flashLease) {
            return false;
        }
        MqttOutboxLock lock(outboxMutex);
        if (!lock.locked) {
            return false;
        }
        File directory = LittleFS.open(MQTT_OUTBOX_DIR);
        if (!directory || !directory.isDirectory()) {
            durablePublishPending.store(false, std::memory_order_release);
            return false;
        }
        File candidate = directory.openNextFile();
        while (candidate) {
            const String path = LittleFSUtil::pathFromEntry(MQTT_OUTBOX_DIR, candidate.name());
            candidate.close();
            if (path.endsWith(".json") && (selectedPath.isEmpty() || path.compareTo(selectedPath) < 0)) {
                selectedPath = path;
            }
            candidate = directory.openNextFile();
        }
        directory.close();
        if (selectedPath.isEmpty()) {
            durablePublishPending.store(false, std::memory_order_release);
            nextDurablePublishAttemptMs = 0;
            return false;
        }

        File file = LittleFS.open(selectedPath, FILE_READ);
        JsonDocument doc(&psramAllocator);
        const DeserializationError error = deserializeJson(doc, file);
        file.close();
        topic = doc["topic"].as<String>();
        message = doc["message"].as<String>();
        retained = doc["retained"].is<bool>() && doc["retained"].as<bool>();
        qos = doc["qos"] | 0;
        const String expectedPrefix = "gaggimate/" + machineTopicId() + "/";
        if (error || !topic.startsWith(expectedPrefix) || message.isEmpty() || qos < 0 || qos > 2) {
            ESP_LOGE(LOG_TAG.c_str(), "Quarantining invalid MQTT outbox record %s", selectedPath.c_str());
            LittleFS.rename(selectedPath, selectedPath + ".rejected");
            return true;
        }
    }
    const String digest = lifecycleDigest(topic, message);
    String restoreId;
    if (topic.endsWith("/rl/control")) {
        JsonDocument control;
        if (!deserializeJson(control, message) && control["action"] == "stop_and_restore_best")
            restoreId = control["request_id"].as<String>();
    }
    std::optional<bool> accepted;
    {
        std::lock_guard<std::mutex> guard(queueMutex);
        if (lifecycleReceipt && lifecycleReceipt->first == digest) accepted = lifecycleReceipt->second;
        else lifecycleReceipt.reset(); // A higher-priority user event can preempt a legacy handoff.

    }
    if (accepted.has_value()) {
        auto flashLease = StorageCoordinator::instance().tryAcquireFlash();
        if (!flashLease) return false;
        MqttOutboxLock lock(outboxMutex);
        if (!lock.locked) return false;
        // Rejected input is quarantined for diagnosis, not retried indefinitely.
        const bool resolved = *accepted ? LittleFSUtil::removeIfExists(selectedPath)
                                       : LittleFS.rename(selectedPath, selectedPath + ".rejected");
        if (resolved) {
            std::lock_guard<std::mutex> guard(queueMutex);
            lifecycleReceipt.reset();
            awaitingLifecycleDigest = "";
        }
        nextDurablePublishAttemptMs = 0;
        return resolved;
    }
    {
        std::lock_guard<std::mutex> guard(queueMutex);
        awaitingLifecycleDigest = digest;
        awaitingRestoreRequestId = restoreId;
    }
    if (!publishNow(topic, message, retained, qos)) {
        nextDurablePublishAttemptMs = millis() + 1000;
        return false;
    }
    // PUBACK only confirms broker receipt. Keep the exact bytes until the
    // container confirms processing; replay after disconnect or power loss.
    nextDurablePublishAttemptMs = millis() + 10000;

    return true;
}

bool MQTTPlugin::publishLiveEvent() {
    LiveEvent event;
    {
        std::lock_guard<std::mutex> guard(queueMutex);
        const unsigned long now = millis();
        while (!liveEvents.empty() && now - liveEvents.front().queuedAtMs > MAX_LIVE_EVENT_AGE_MS) {
            liveEvents.pop_front();
        }
        if (liveEvents.empty()) {
            return false;
        }
        event = std::move(liveEvents.front());
        liveEvents.pop_front();
    }

    JsonDocument doc(&psramAllocator);
    doc["schema_version"] = 1;
    switch (event.kind) {
    case LiveEventKind::Started:
        doc["event_type"] = "live_shot_started";
        doc["shot_id"] = event.started.shotId;
        doc["machine_id"] = event.started.machineId;
        doc["timestamp_ms"] = event.started.startedAtMs;
        doc["sample_interval_ms"] = event.started.sampleIntervalMs;
        doc["weight_source"] = event.started.weightSource;
        doc["flow_source"] = event.started.flowSource;
        if (!event.started.beanContextId.empty()) {
            doc["bean_context_id"] = event.started.beanContextId;
        }
        if (!event.started.profileId.empty()) {
            doc["profile_id"] = event.started.profileId;
        }
        if (event.started.doseG > 0.0f) {
            doc["dose_g"] = event.started.doseG;
        }
        if (event.started.targetYieldG > 0.0f) {
            doc["target_yield_g"] = event.started.targetYieldG;
        }
        doc["is_adaptive_profile"] = event.started.isAdaptiveProfile;
        doc["style_min_pressure_bar"] = event.started.styleMinPressureBar;
        doc["style_max_pressure_bar"] = event.started.styleMaxPressureBar;
        doc["style_max_flow_ml_s"] = event.started.styleMaxFlowMlS;
        doc["style_primary_mode"] = event.started.stylePrimaryMode;
        doc["live_assist_enabled"] = event.started.liveAssistEnabled;
        doc["dial_in_active"] = event.started.dialInActive;
        doc["taste_learning_enabled"] = event.started.tasteLearningEnabled;
        break;
    case LiveEventKind::Sample: {
        doc["event_type"] = "live_shot_sample";
        doc["shot_id"] = event.sample.shotId;
        doc["machine_id"] = event.sample.machineId;
        doc["timestamp_ms"] = event.sample.timestampMs;
        doc["sequence"] = event.sample.sequence;
        doc["elapsed_ms"] = event.sample.sample.elapsedMs;
        JsonObject sample = doc["sample"].to<JsonObject>();
        sample["pressure_bar"] = event.sample.sample.pressure;
        sample["pressure_target_bar"] = event.sample.sample.targetPressure;
        sample["pump_flow_ml_s"] = event.sample.sample.pumpFlow;
        sample["pump_flow_target_ml_s"] = event.sample.sample.targetFlow;
        sample["beverage_flow_g_s"] = event.sample.sample.flow;
        sample["weight_g"] = event.sample.sample.weight;
        sample["temperature_c"] = event.sample.sample.temperature;
        sample["temperature_target_c"] = event.sample.sample.targetTemperature;
        sample["pump_target_mode"] = static_cast<uint8_t>(event.sample.sample.pumpTargetMode);
        sample["valve_open"] = event.sample.sample.valveOpen;
        if (event.sample.sample.waterPumped.has_value() && std::isfinite(*event.sample.sample.waterPumped)) {
            sample["water_pumped_ml"] = *event.sample.sample.waterPumped;
        }
        break;
    }
    case LiveEventKind::Ended:
        doc["event_type"] = "live_shot_ended";
        doc["shot_id"] = event.ended.shotId;
        doc["machine_id"] = event.ended.machineId;
        doc["timestamp_ms"] = event.ended.endedAtMs;
        doc["final_sequence"] = event.ended.finalSequence;
        doc["elapsed_ms"] = event.ended.elapsedMs;
        doc["end_state"] = event.ended.endState;
        break;
    }
    String payload;
    serializeJson(doc, payload);
    const String topic = "gaggimate/" + machineTopicId() + "/rl/shot/live";
    publishNow(topic, payload, false, 0);
    return true;
}

bool MQTTPlugin::publishQueuedMessage() {
    OutboundMessage message;
    {
        std::lock_guard<std::mutex> guard(queueMutex);
        if (outboundMessages.empty()) {
            return false;
        }
        message = std::move(outboundMessages.front());
        outboundMessages.pop_front();
    }
    publishNow(message.topic, message.message, message.retained, message.qos);
    return true;
}

#if GAGGIMATE_ENABLE_LEGACY_HOME_ASSISTANT_MQTT
void MQTTPlugin::publishBrewState(const char *state) {
    JsonDocument doc;
    doc["state"] = state;
    doc["timestamp"] = EpochTime::now();
    String json;
    serializeJson(doc, json);
    publish("controller/brew/state", json.c_str());
}
#endif

void MQTTPlugin::publishPendingControllerState() {
    if (!mqttWasConnected.load(std::memory_order_acquire) || !controller)
        return;

    const PendingMachineState machineState =
        pendingMachineState.exchange(PendingMachineState::None, std::memory_order_acq_rel);
    switch (machineState) {
    case PendingMachineState::Idle:
        publishMachineState("idle");
        break;
    case PendingMachineState::Brewing:
        publishMachineState("brewing");
        break;
    case PendingMachineState::Standby:
        publishMachineState("standby");
        break;
    case PendingMachineState::None:
        break;
    }

#if GAGGIMATE_ENABLE_LEGACY_HOME_ASSISTANT_MQTT
    if (!controller->getSettings().isHomeAssistant()) {
        pendingMode.store(-1, std::memory_order_release);
        pendingBrewState.store(-1, std::memory_order_release);
        temperaturePublishPending.store(false, std::memory_order_release);
        targetTemperaturePublishPending.store(false, std::memory_order_release);
        return;
    }

    const int controllerMode = pendingMode.exchange(-1, std::memory_order_acq_rel);
    if (controllerMode >= 0) {
        const char *modeStr = "Unknown";
        switch (controllerMode) {
        case MODE_STANDBY:
            modeStr = "Standby";
            break;
        case MODE_BREW:
            modeStr = "Brew";
            break;
        case MODE_STEAM:
            modeStr = "Steam";
            break;
        case MODE_WATER:
            modeStr = "Water";
            break;
        case MODE_GRIND:
            modeStr = "Grind";
            break;
        default:
            break;
        }
        char json[100];
        snprintf(json, sizeof(json), R"({"mode":%d,"mode_str":"%s"})", controllerMode, modeStr);
        publish("controller/mode", json);
    }

    const int brewState = pendingBrewState.exchange(-1, std::memory_order_acq_rel);
    if (brewState >= 0)
        publishBrewState(brewState == 1 ? "brewing" : "not brewing");

    const unsigned long now = millis();
    if (temperaturePublishPending.load(std::memory_order_acquire) &&
        (lastLegacyTemperaturePublishMs == 0 || now - lastLegacyTemperaturePublishMs >= 1000) &&
        temperaturePublishPending.exchange(false, std::memory_order_acq_rel)) {
        const float temperature = pendingTemperature.load(std::memory_order_relaxed);
        if (temperature != lastTemperature) {
            char json[50];
            snprintf(json, sizeof(json), R"({"temperature":%02f})", temperature);
            publish("boilers/0/temperature", json);
            lastTemperature = temperature;
            lastLegacyTemperaturePublishMs = now;
        }
    }

    if (targetTemperaturePublishPending.exchange(false, std::memory_order_acq_rel)) {
        char json[50];
        snprintf(json, sizeof(json), R"({"temperature":%02f})",
                 pendingTargetTemperature.load(std::memory_order_relaxed));
        publish("boilers/0/targetTemperature", json);
    }
#endif
}

void MQTTPlugin::publishMachineState(const char *state, const bool force) {
    if (!force && !isAutoTuningParticipating())
        return;

    Settings const &settings = controller->getSettings();
    JsonDocument doc;
    doc["event_type"] = "machine_state";
    doc["schema_version"] = 1;
    doc["machine_id"] = machineId();
    doc["machine_adapter"] = "gaggimate";
    doc["timestamp"] = EpochTime::now();
    doc["state"] = state;
    doc["local_optimization_enabled"] = localOptimizationEnabled();
    doc["community_upload_enabled"] = settings.isRLCommunityUploadEnabled();
    doc["community_upload_owner"] = "espressorl";
    AutoTuningPayloadMetadata::addRecipe(controller, doc);
    AutoTuningPayloadMetadata::addProfile(controller, doc);
    addUartDiagnostics(doc);

    String json;
    serializeJson(doc, json);
    publish("machine/state", json.c_str(), true, 1);
}

void MQTTPlugin::publishOptimizerSettings() {
    if (!mqttWasConnected || !controller || !isAutoTuningEnabled())
        return;

    Settings const &settings = controller->getSettings();
    JsonDocument doc;
    doc["event_type"] = "optimizer_settings";
    doc["schema_version"] = 1;
    doc["machine_id"] = machineId();
    doc["timestamp"] = EpochTime::now();
    doc["optimizer_mode"] = settings.getRLOptimizerMode();
    doc["cpbo_profile_name"] = settings.getRLCPBOProfileName();
    doc["cpbo_comparison_mode"] = settings.getRLCPBOComparisonMode();
    AutoTuning::RecipeDomain const recipeDomain = settings.getRLRecipeDomain();
    JsonObject recipeDomainJson = doc["recipe_domain"].to<JsonObject>();
    recipeDomainJson["grind_radius_steps"] = recipeDomain.grindRadiusSteps;
    recipeDomainJson["dose_min_g"] = recipeDomain.doseMinG;
    recipeDomainJson["dose_max_g"] = recipeDomain.doseMaxG;
    recipeDomainJson["target_output_min_g"] = recipeDomain.targetOutputMinG;
    recipeDomainJson["target_output_max_g"] = recipeDomain.targetOutputMaxG;
    doc["bean_context_id"] = beanContextId();
    doc["grinder_context_id"] = grinderContextId();
    JsonDocument tasteGoal;
    AutoTuning::activeTasteGoal(settings, tasteGoal);
    doc["taste_goal"].set(tasteGoal.as<JsonVariantConst>());
    if (controller->getProfileManager()) {
        Profile const &profile = controller->getProfileManager()->getSelectedProfile();
        doc["profile_id"] = profile.id;
        doc["profile_label"] = profile.label;
    }
    doc["live_assist_enabled"] = !settings.isRLOnBoardShadowOnly();
    doc["taste_learning_enabled"] = settings.isRLOnBoardTasteLearning();
    doc["local_optimization_enabled"] = localOptimizationEnabled();
    doc["source"] = "gaggimate_mqtt";

    String json;
    serializeJson(doc, json);
    publish("rl/settings", json.c_str(), true);
}

bool MQTTPlugin::publishOptimizerControl(Event const &event) {
    if (!controller || !isAutoTuningEnabled())
        return false;
    const String action = event.getString("action");
    const String runId = event.getString("optimization_run_id");
    const String requestId = event.getString("request_id");
    if (action.isEmpty() || runId.isEmpty() || requestId.isEmpty())
        return false;

    JsonDocument doc;
    doc["event_type"] = "optimizer_control";
    doc["schema_version"] = 1;
    doc["request_id"] = requestId;
    doc["optimization_run_id"] = runId;
    doc["action"] = action;
    const String controlBeanId = event.getString("bean_context_id");
    if (!controlBeanId.isEmpty()) {
        doc["bean_context_id"] = controlBeanId;
    }
    doc["machine_id"] = machineId();
    doc["timestamp"] = EpochTime::now();
    doc["source"] = "gaggimate_mqtt";

    String json;
    serializeJson(doc, json);
    return publish("rl/control", json.c_str(), false, 1, true);
}

void MQTTPlugin::loop() {
    handleConnectionReady();
    drainInbound();
    publishPendingControllerState();
}

void MQTTPlugin::enqueueInbound(const String &topic, const String &payload) {
    {
        std::lock_guard<std::mutex> guard(queueMutex);
        if (inboundMessages.size() >= MAX_INBOUND_MESSAGES) {
            ESP_LOGW(LOG_TAG.c_str(), "Dropping oldest inbound MQTT message because the controller queue is full");
            inboundMessages.pop_front();
        }
        inboundMessages.push_back(InboundMessage{topic, payload});
    }
}

void MQTTPlugin::drainInbound() {
    for (size_t handled = 0; handled < 4; handled++) {
        InboundMessage message;
        {
            std::lock_guard<std::mutex> guard(queueMutex);
            if (inboundMessages.empty()) {
                return;
            }
            message = std::move(inboundMessages.front());
            inboundMessages.pop_front();
        }
        if (message.topic.endsWith("/rl/recommendation")) {
            handleRecommendation(message.payload);
        } else if (message.topic.endsWith("/rl/status")) {
            handleStatus(message.payload);
        } else if (message.topic.endsWith("/rl/shot/ack")) {
            handleShotDeliveryAck(message.payload);
        } else if (message.topic.endsWith("/rl/live/command")) {
            handleLiveControlCommand(message.payload);
        } else if (message.topic.endsWith("/rl/lifecycle/ack")) {
            JsonDocument receipt;
            String rejectedRestore;
            if (!deserializeJson(receipt, message.payload)) {
                std::lock_guard<std::mutex> guard(queueMutex);
                auto accepted = AutoTuning::acceptedLifecycleReceipt(receipt.as<JsonObjectConst>(),
                    machineId().c_str(), awaitingLifecycleDigest.c_str());
                if (accepted.has_value()) {
                    lifecycleReceipt = std::make_pair(awaitingLifecycleDigest, *accepted);
                    if (!*accepted) rejectedRestore = awaitingRestoreRequestId;
                    if (connectionTaskHandle) xTaskNotifyGive(connectionTaskHandle);
                }
            }
            if (!rejectedRestore.isEmpty() && controller &&
                rejectedRestore == controller->getSettings().getRLRestoreBestRequestId()) failRestoreBest();
        }
    }
}

void MQTTPlugin::handleRecommendation(const String &payload) {
    if (!pluginManager || !isAutoTuningEnabled()) {
        clearLatestRecommendation();
        return;
    }
    if (payload.isEmpty()) {
        clearLatestRecommendationAndNotify();
        return;
    }
    JsonDocument doc;
    DeserializationError error = deserializeJson(doc, payload);
    if (error || !doc.is<JsonObject>()) {
        clearLatestRecommendationAndNotify();
        return;
    }
    const EpochTime::Seconds receivedAt = EpochTime::now();
    if (receivedAt < EpochTime::MIN_VALID) {
        clearLatestRecommendationAndNotify();
        return;
    }

    AutoTuning::Recommendation recommendation;
    String recommendationError;
    if (!AutoTuningJsonCodec::parseRecommendation(doc.as<JsonVariantConst>(), recommendation, recommendationError)) {
        ESP_LOGW(LOG_TAG.c_str(), "Rejected malformed recommendation: %s", recommendationError.c_str());
        clearLatestRecommendationAndNotify();
        return;
    }
    const bool actionableStatus = recommendation.status == AutoTuning::RecommendationStatus::Pending ||
                                  recommendation.status == AutoTuning::RecommendationStatus::Shown;
    const bool attributionStatus = recommendation.status == AutoTuning::RecommendationStatus::Accepted ||
                                   recommendation.status == AutoTuning::RecommendationStatus::Edited;
    const bool restoreBest = restoreBestAuthorized(recommendation);
    if ((!isAutoTuningParticipating() && !restoreBest) ||
        (recommendation.mode == AutoTuning::RecommendationMode::RestoreBest && !restoreBest)) return;
    const bool matchingMode = restoreBest || (recommendation.mode == AutoTuning::RecommendationMode::CpboGlobalPrevious &&
                               recommendation.comparisonMode == AutoTuning::ComparisonMode::GlobalPrevious) ||
                              (recommendation.mode == AutoTuning::RecommendationMode::CpboBestIncumbent &&
                               recommendation.comparisonMode == AutoTuning::ComparisonMode::BestIncumbent);
    const bool timestampsPlausible =
        (recommendation.createdAt <= 0 || EpochTime::plausible(recommendation.createdAt, receivedAt)) &&
        (recommendation.updatedAt <= 0 || EpochTime::plausible(recommendation.updatedAt, receivedAt)) &&
        (!recommendation.expiresAt.has_value() ||
         (EpochTime::plausible(*recommendation.expiresAt, receivedAt) && *recommendation.expiresAt > receivedAt));
    if (recommendation.machineId != machineId().c_str() || (!actionableStatus && !attributionStatus) || !matchingMode ||
        !timestampsPlausible ||
        (recommendation.preferenceFeedbackRequired && recommendation.sourceShotId != recommendation.comparisonAnchorShotId)) {
        if (restoreBest) failRestoreBest();
        clearLatestRecommendationAndNotify();
        return;
    }

    AutoTuning::TasteGoal activeTasteGoal;
    String tasteGoalError;
    if (!AutoTuning::activeTasteGoal(controller->getSettings(), activeTasteGoal, &tasteGoalError)) {
        if (restoreBest) failRestoreBest();
        clearLatestRecommendationAndNotify();
        return;
    }
    Settings const &settings = controller->getSettings();
    auto *profiles = controller->getProfileManager();
    if (!profiles || !AutoTuning::recommendationContextMatches(recommendation, machineId().c_str(),
            settings.getRLBeanContextId().c_str(), settings.getRLGrinderContextId().c_str(),
            profiles->getSelectedProfile().id.c_str(), activeTasteGoal)) {
        if (restoreBest) failRestoreBest();
        clearLatestRecommendationAndNotify();
        return;
    }

    String grindProjectionReason;
    const bool grindProjectionValid =
        actionableStatus ? rebaseRecommendationGrindProjection(recommendation, settings, grindProjectionReason)
                         : validateAppliedRecommendationGrindProjection(recommendation, settings, grindProjectionReason);
    if (!grindProjectionValid) {
        ESP_LOGW(LOG_TAG.c_str(), "Rejected invalid recommendation: %s", grindProjectionReason.c_str());
        if (restoreBest) failRestoreBest();
        clearLatestRecommendationAndNotify();
        return;
    }
    const AutoTuning::RecommendationTargets targets{recommendation.nextDoseG, recommendation.targetYieldG,
                                                    recommendation.targetRatio, recommendation.grindDeltaStepsFromCurrent};
    std::string validationReason;
    if (!AutoTuning::validateRecommendationTargets(targets, settings.getRLRecipeDomain(), validationReason)) {
        ESP_LOGW(LOG_TAG.c_str(), "Rejected invalid recommendation: %s", validationReason.c_str());
        if (restoreBest) failRestoreBest();
        clearLatestRecommendationAndNotify();
        return;
    }
    completeRecommendationAbsoluteProjection(recommendation, settings, actionableStatus);
    if (recommendation.createdAt <= 0) {
        recommendation.createdAt = receivedAt;
    }
    if (recommendation.updatedAt <= 0) {
        recommendation.updatedAt = recommendation.createdAt;
    }

    hasRecommendation = true;
    latestRecommendation = recommendation;
    persistRecommendationView();

    Event event;
    event.id = "rl:recommendation:received";
    event.setPayload(recommendation);
    pluginManager->trigger(event);

    AutoTuning::AutoTuningRecordStorePort *store = controller->getAutoTuningRecordStore();
    if (store) {
        store->storeRecommendation(recommendation);
    }
    if (restoreBest && actionableStatus && controller->getSettings().getRLRestoreBestStatus() == "pending") {
        const bool restored = !controller->isActive() && applyLatestRecommendation();
        auto &settings = controller->getSettings();
        settings.setRLOptimizationPaused(true);
        settings.setRLRestoreBestStatus(restored ? "restored" : "failed");
        if (restored && !settings.isRLOnBoardShadowOnly() && !settings.getRLBeanContextId().isEmpty()) {
            settings.setRLOnBoardTasteLearning(true);
        }
        settings.save(true);
        pluginManager->trigger("rl:restore:state");
        // Drop unfinished prompts without asserting a taste comparison.
        Event clear;
        clear.id = "rl:prompts:invalidated";
        pluginManager->trigger(clear);
        publishOptimizerSettings();
        publishMachineState("idle", true);
    } else if (restoreBest && attributionStatus && controller->getSettings().getRLRestoreBestStatus() == "pending") {
        // A reboot may occur between applying the recipe and persisting the
        // completion marker. An accepted broker record alone cannot prove the
        // local recipe is restored; allow an explicit retry instead of waiting.
        failRestoreBest();
    }
}

void MQTTPlugin::handleShotDeliveryAck(const String &payload) {
    if (!pluginManager || !controller ||
        (!offBoardCommunityUploadActive() &&
         !AutoTuning::Router(controller->getSettings().getRLOptimizerConfiguration(), this).routeOffBoardTransport()) ||
        payload.isEmpty()) {
        return;
    }
    JsonDocument doc;
    if (deserializeJson(doc, payload) || !doc.is<JsonObject>()) {
        ESP_LOGW(LOG_TAG.c_str(), "Rejected malformed shot delivery acknowledgement");
        return;
    }
    AutoTuning::ShotDeliveryAcknowledgement acknowledgement;
    String error;
    if (!AutoTuningJsonCodec::parseShotAcknowledgement(doc.as<JsonVariantConst>(), acknowledgement, error) ||
        acknowledgement.machineId != machineId().c_str() ||
        !EpochTime::plausible(acknowledgement.timestamp)) {
        ESP_LOGW(LOG_TAG.c_str(), "Rejected shot receipt: %s", error.c_str());
        return;
    }
    Event event;
    event.id = "rl:shot:delivery:ack";
    event.setString("shot_id", acknowledgement.shotId.c_str());
    event.setString("outcome", acknowledgement.outcome.c_str());
    event.setString("reason", acknowledgement.reason.c_str());
    event.setInt("retryable", acknowledgement.outcome == "transient_failure" ? 1 : 0);
    event.setInt64("timestamp", acknowledgement.timestamp);
    event.setPayload(std::move(acknowledgement));
    pluginManager->trigger(event);
}

void MQTTPlugin::handleLiveControlCommand(const String &payload) {
    if (!controller || !isAutoTuningEnabled() || payload.isEmpty()) {
        return;
    }
    JsonDocument doc;
    if (deserializeJson(doc, payload) || !doc.is<JsonObject>()) {
        return;
    }
    if ((doc["schema_version"] | 0) != 1 || mqttJsonString(doc["event_type"]) != "live_control_command" ||
        mqttJsonString(doc["machine_id"]) != machineId()) {
        return;
    }
    const String shotId = mqttJsonString(doc["shot_id"]);
    if (shotId.isEmpty()) {
        return;
    }
    if (!mqttJsonNumber(doc["sequence"])) {
        return;
    }
    const long seqLong = doc["sequence"].as<long>();
    if (seqLong < 0 || seqLong > 65535) {
        return;
    }
    const uint16_t seq = static_cast<uint16_t>(seqLong);
    {
        std::lock_guard<std::mutex> guard(queueMutex);
        if (activeLiveShotId_.isEmpty() || shotId != activeLiveShotId_) {
            return;
        }
        if (hasLastLiveCommandSeq_ && seq <= lastLiveCommandSeq_) {
            return;
        }
    }
    if (!mqttJsonNumber(doc["pump_mode"]) || !mqttJsonNumber(doc["pressure_target_bar"]) ||
        !mqttJsonNumber(doc["flow_target_ml_s"]) || !mqttJsonNumber(doc["yield_stop_g"])) {
        return;
    }
    const int pumpModeRaw = doc["pump_mode"].as<int>();
    if (pumpModeRaw != 1 && pumpModeRaw != 2) {
        return;
    }
    const float pressureTarget = doc["pressure_target_bar"].as<float>();
    const float flowTarget = doc["flow_target_ml_s"].as<float>();
    const float yieldStop = doc["yield_stop_g"].as<float>();
    if (!std::isfinite(pressureTarget) || pressureTarget < 0.5f || pressureTarget > 10.5f ||
        !std::isfinite(flowTarget) || flowTarget < 0.4f || flowTarget > 8.0f || !std::isfinite(yieldStop) ||
        yieldStop < 10.0f || yieldStop > 120.0f) {
        return;
    }
    const int rawLeaseMs = doc["lease_duration_ms"] | 750;
    const uint32_t leaseMs = static_cast<uint32_t>(std::clamp(rawLeaseMs, 250, 1000));
    const bool fullEnvelope = doc["full_envelope_mode"] | false;
    const bool cmdShadowMode = doc["shadow_mode"] | true;
    const int actorInferenceUs = std::max(0, doc["actor_inference_us"] | 0);
    const bool forceShadow = controller->getSettings().isRLOnBoardShadowOnly() || cmdShadowMode;

    LiveLeasePumpMode phaseBaseMode = LiveLeasePumpMode::SIMPLE;
    {
        std::lock_guard<std::recursive_mutex> processGuard(controller->getProcessLock());
        Process *process = controller->getProcess();
        if (process && process->getType() == MODE_BREW) {
            auto *brew = static_cast<BrewProcess *>(process);
            if (brew->isAdvancedPump()) {
                phaseBaseMode = (brew->getBasePumpTarget() == PumpTarget::PUMP_TARGET_FLOW)
                                    ? LiveLeasePumpMode::FLOW
                                    : LiveLeasePumpMode::PRESSURE;
            }
        }
    }

    const LiveLeasePumpMode proposedMode = (pumpModeRaw == 2) ? LiveLeasePumpMode::FLOW : LiveLeasePumpMode::PRESSURE;
    LiveBrewLeaseCommand leaseCmd;
    leaseCmd.mode = resolveStandardProfileLeaseMode(proposedMode, phaseBaseMode, fullEnvelope);
    leaseCmd.pressureTargetBar = pressureTarget;
    leaseCmd.flowTargetMlS = flowTarget;
    leaseCmd.hasYieldStopTarget = fullEnvelope;
    leaseCmd.yieldStopTargetG = yieldStop;
    leaseCmd.leaseDurationMs = leaseMs;
    leaseCmd.shadowOnly = forceShadow;
    leaseCmd.fullEnvelopeMode = fullEnvelope;

    const LiveBrewTargetApplyStatus applyStatus = controller->applyLeasedLiveBrewTarget(leaseCmd, forceShadow);
    const bool accepted = (applyStatus == LiveBrewTargetApplyStatus::APPLIED);
    uint32_t tickCount = 0;
    {
        std::lock_guard<std::mutex> guard(queueMutex);
        lastLiveCommandSeq_ = seq;
        hasLastLiveCommandSeq_ = true;
        tickCount = ++liveCommandTickCount_;
    }

    if (pluginManager && (tickCount == 1 || (tickCount % 4) == 0)) {
        float baseP = pressureTarget;
        float baseQ = flowTarget;
        float effectiveP = pressureTarget;
        float effectiveQ = flowTarget;
        LiveBrewLeaseDiagnostics diag;
        bool leaseActive = false;
        {
            std::lock_guard<std::recursive_mutex> processGuard(controller->getProcessLock());
            Process *process = controller->getProcess();
            if (process && process->getType() == MODE_BREW) {
                auto *brew = static_cast<BrewProcess *>(process);
                if (brew->isAdvancedPump()) {
                    baseP = brew->getBasePumpPressure();
                    baseQ = brew->getBasePumpFlow();
                }
                diag = brew->getLiveLeaseDiagnostics();
                leaseActive = diag.currentlyActive;
                if (leaseActive && brew->isAdvancedPump()) {
                    effectiveP = brew->getPumpPressure();
                    effectiveQ = brew->getPumpFlow();
                }
            }
        }
        Event liveEv;
        liveEv.id = "rl:onboard:live";
        liveEv.setInt("shadow_only", forceShadow ? 1 : 0);
        liveEv.setInt("active", (accepted && leaseActive && !forceShadow) ? 1 : 0);
        liveEv.setInt("mode", static_cast<int>(leaseCmd.mode));
        liveEv.setFloat("base_p", baseP);
        liveEv.setFloat("mpc_p", forceShadow ? pressureTarget : effectiveP);
        liveEv.setFloat("base_q", baseQ);
        liveEv.setFloat("mpc_q", forceShadow ? flowTarget : effectiveQ);
        liveEv.setFloat("kf_offset", yieldStop);
        liveEv.setInt("mpc_us", actorInferenceUs);
        liveEv.setInt("eval_count", static_cast<int>(tickCount));
        liveEv.setInt("shadow_count", static_cast<int>(diag.shadowCount));
        liveEv.setInt("applied_count", static_cast<int>(diag.appliedCount));
        liveEv.setInt("rejected_count", static_cast<int>(diag.rejectedCount));
        liveEv.setInt("expired_count", static_cast<int>(diag.expiredCount));
        pluginManager->trigger(liveEv);
    }
}

void MQTTPlugin::handleStatus(const String &payload) {
    if (!pluginManager || (!isAutoTuningEnabled() && !offBoardCommunityUploadActive()))
        return;
    JsonDocument doc;
    DeserializationError error = deserializeJson(doc, payload);
    if (error)
        return;

    latestStatusSeen = true;
    latestAddonOnline = doc["addon_online"] | false;
    latestStatusTimestamp = mqttJsonEpochOrZero(doc["timestamp"]);
    latestStatusLastShotId = mqttJsonString(doc["last_shot_id"]);
    latestStatusLastShotAt = mqttJsonEpochOrZero(doc["last_shot_at"]);
    latestStatusLastShotType = mqttJsonString(doc["last_shot_type"]);
    latestStatusLastShotTimeS = doc["last_shot_time_s"] | 0.0f;
    latestStatusLastShotBeverageOutG = doc["last_shot_beverage_out_g"] | 0.0f;
    latestStatusLastShotTargetYieldG = doc["last_shot_target_yield_g"] | 0.0f;
    // Status is diagnostic and can lag or be published for a different machine
    // state transition. Only the retained recommendation topic may create or
    // clear the recommendation state used by capture and the UIs.
    latestStatusLastRecommendationId = mqttJsonString(doc["last_recommendation_id"]);
    latestStatusLastRecommendationAt = mqttJsonEpochOrZero(doc["last_recommendation_at"]);
    latestStatusRecommendationApplyStatus = mqttJsonString(doc["recommendation_apply_status"]);
    latestStatusMode = mqttJsonString(doc["mode"]);
    latestStatusOptimizerProfileId = mqttJsonString(doc["optimizer_profile_id"]);
    latestStatusOptimizerProfileLabel = mqttJsonString(doc["optimizer_profile_label"]);
    latestStatusOptimizerConfiguredMode = mqttJsonString(doc["optimizer_configured_mode"]);
    latestStatusOptimizerEffectiveMode = mqttJsonString(doc["optimizer_effective_mode"]);
    latestStatusOptimizerFallbackReason = mqttJsonString(doc["optimizer_fallback_reason"]);
    latestStatusCPBOProfileName = mqttJsonString(doc["cpbo_profile_name"]);
    latestStatusCPBOComparisonMode = mqttJsonString(doc["cpbo_comparison_mode"]);
    latestStatusCPBOOptimizationRunId = mqttJsonString(doc["cpbo_optimization_run_id"]);
    const bool wasConverged = latestStatusCPBOLocallyConverged;
    latestStatusCPBOLocallyConverged = doc["cpbo_locally_converged"] | false;
    latestStatusCPBOStoppedByUser = doc["cpbo_stopped_by_user"] | false;
    latestStatusCPBOBestShotId = mqttJsonString(doc["cpbo_best_shot_id"]);
    latestStatusCPBOTrustRegionLength = doc["cpbo_trust_region_length"] | 0.0f;
    latestStatusCPBOTrustRegionSuccessCount = doc["cpbo_trust_region_success_count"] | 0;
    latestStatusCPBOTrustRegionFailureCount = doc["cpbo_trust_region_failure_count"] | 0;
    latestStatusCPBOLastTransitionAction = mqttJsonString(doc["cpbo_last_transition_action"]);
    latestStatusLocalShotCount = doc["local_shot_count"] | 0;
    latestStatusLiveAssistReady = doc["live_assist_ready"] | false;
    latestStatusLiveAssistModelsLoaded = doc["live_assist_models_loaded"] | false;
    {
        const String laMode = mqttJsonString(doc["live_assist_control_mode"]);
        latestStatusLiveAssistControlMode = laMode.isEmpty() ? String("static_profile_3d") : laMode;
    }
    latestStatusLiveAssistActorHistoryPairs = std::max(0, doc["live_assist_actor_history_pairs"] | 0);
    latestStatusLiveAssistLastTickUs = std::max(0, doc["live_assist_last_tick_us"] | 0);
    latestStatusUploadQueueCount = doc["upload_queue_count"] | 0;
    latestStatusUploadQueueRejectedCount = doc["upload_queue_rejected_count"] | 0;
    latestStatusUploadQueueLastRejectedId = mqttJsonString(doc["upload_queue_last_rejected_id"]);
    latestStatusUploadQueueLastRejectedRecordId = mqttJsonString(doc["upload_queue_last_rejected_record_id"]);
    latestStatusUploadQueueLastRejectedError = mqttJsonString(doc["upload_queue_last_rejected_error"]);
    latestStatusCommunityUploadEnabled = doc["community_upload_enabled"] | false;
    latestStatusRuntimeHealthStatus = mqttJsonString(doc["runtime_health_status"]);
    latestStatusRuntimeHealthSummary = mqttJsonString(doc["runtime_health_summary"]);
    latestStatusRuntimeHealthWarningsJson = "[]";
    latestStatusRuntimeHealthWaitingReasonsJson = "[]";
    latestStatusAutoTuningDiagnosticStepsJson = "[]";
    latestStatusRuntimeHealthStorageBackend = mqttJsonString(doc["runtime_health_storage_backend"]);
    latestStatusRuntimeHealthStorageAvailable = doc["runtime_health_storage_available"] | false;
    latestStatusRuntimeHealthUploadConfigured = doc["runtime_health_upload_configured"] | false;
    latestStatusRuntimeHealthCommunityUploadRequested = doc["runtime_health_community_upload_requested"] | false;
    latestStatusRuntimeHealthPendingUploadCount = doc["runtime_health_pending_upload_count"] | 0;
    latestStatusRuntimeHealthFailedUploadCount = doc["runtime_health_failed_upload_count"] | 0;
    latestStatusRuntimeHealthRejectedUploadCount = doc["runtime_health_rejected_upload_count"] | 0;
    latestStatusGrinderCatalogSearchUrl = mqttJsonString(doc["grinder_catalog_search_url"]);
    latestStatusRecentShotsJson = "[]";
    if (doc["runtime_health_warnings"].is<JsonArray>()) {
        String warnings;
        serializeJson(doc["runtime_health_warnings"], warnings);
        if (warnings.length() <= 768) {
            latestStatusRuntimeHealthWarningsJson = warnings;
        }
    }
    if (doc["runtime_health_waiting_reasons"].is<JsonArray>()) {
        String reasons;
        serializeJson(doc["runtime_health_waiting_reasons"], reasons);
        if (reasons.length() <= 768) {
            latestStatusRuntimeHealthWaitingReasonsJson = reasons;
        }
    }
    if (doc["auto_tuning_diagnostic_steps"].is<JsonArray>()) {
        String steps;
        serializeJson(doc["auto_tuning_diagnostic_steps"], steps);
        if (steps.length() <= 2048) {
            latestStatusAutoTuningDiagnosticStepsJson = steps;
        }
    }
    if (doc["recent_shots"].is<JsonArray>()) {
        String recent;
        serializeJson(doc["recent_shots"], recent);
        if (recent.length() <= 4096) {
            latestStatusRecentShotsJson = recent;
        }
    }
#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL)
    const bool onBoardOwnsCommunity =
        controller->getSettings().getRLAutoTuningProviderMode() == AutoTuning::PROVIDER_ON_BOARD;
#else
    const bool onBoardOwnsCommunity = false;
#endif
    if (!onBoardOwnsCommunity) {
        Event cloud;
        cloud.id = "rl:community-upload:status";
        cloud.setInt("requested", controller->getSettings().isRLCommunityUploadEnabled());
        cloud.setInt("effective", latestStatusCommunityUploadEnabled && latestStatusRuntimeHealthUploadConfigured);
        cloud.setInt("configured", latestStatusRuntimeHealthUploadConfigured);
        cloud.setInt("storage_available", true);
        cloud.setString("storage_backend", "container");
        cloud.setInt("pending_count", latestStatusUploadQueueCount);
        cloud.setInt("failed_count", doc["upload_queue_failed_count"] | 0);
        cloud.setInt("rejected_count", latestStatusUploadQueueRejectedCount);
        cloud.setString("status", latestStatusCommunityUploadEnabled && latestStatusRuntimeHealthUploadConfigured ? "ready" : "attention");
        cloud.setString("summary", latestStatusCommunityUploadEnabled
            ? (latestStatusRuntimeHealthUploadConfigured ? "EspressoRL container owns cloud delivery" : "Configure cloud registration in the EspressoRL container")
            : "Enable community upload in the EspressoRL container");
        pluginManager->trigger(cloud);
    }
    Event event;
    event.id = "rl:status:received";
    event.setInt("seen", latestStatusSeen ? 1 : 0);
    event.setInt("addon_online", latestAddonOnline ? 1 : 0);
    event.setInt64("timestamp", latestStatusTimestamp);
    event.setString("last_shot_id", latestStatusLastShotId);
    event.setInt64("last_shot_at", latestStatusLastShotAt);
    event.setString("last_shot_type", latestStatusLastShotType);
    event.setInt("last_shot_time_s_x10", static_cast<int>(latestStatusLastShotTimeS * 10.0f));
    event.setInt("last_shot_beverage_out_g_x10", static_cast<int>(latestStatusLastShotBeverageOutG * 10.0f));
    event.setInt("last_shot_target_yield_g_x10", static_cast<int>(latestStatusLastShotTargetYieldG * 10.0f));
    event.setString("last_recommendation_id", latestStatusLastRecommendationId);
    event.setInt64("last_recommendation_at", latestStatusLastRecommendationAt);
    event.setString("recommendation_apply_status", latestStatusRecommendationApplyStatus);
    event.setString("mode", latestStatusMode);
    event.setString("optimizer_profile_id", latestStatusOptimizerProfileId);
    event.setString("optimizer_profile_label", latestStatusOptimizerProfileLabel);
    event.setString("optimizer_configured_mode", latestStatusOptimizerConfiguredMode);
    event.setString("optimizer_effective_mode", latestStatusOptimizerEffectiveMode);
    event.setString("optimizer_fallback_reason", latestStatusOptimizerFallbackReason);
    event.setString("cpbo_profile_name", latestStatusCPBOProfileName);
    event.setString("cpbo_comparison_mode", latestStatusCPBOComparisonMode);
    event.setString("cpbo_optimization_run_id", latestStatusCPBOOptimizationRunId);
    event.setInt("cpbo_locally_converged", latestStatusCPBOLocallyConverged ? 1 : 0);
    event.setInt("cpbo_stopped_by_user", latestStatusCPBOStoppedByUser ? 1 : 0);
    event.setString("cpbo_best_shot_id", latestStatusCPBOBestShotId);
    event.setString("cpbo_trust_region_length", String(latestStatusCPBOTrustRegionLength, 8));
    event.setInt("cpbo_trust_region_success_count", latestStatusCPBOTrustRegionSuccessCount);
    event.setInt("cpbo_trust_region_failure_count", latestStatusCPBOTrustRegionFailureCount);
    event.setString("cpbo_last_transition_action", latestStatusCPBOLastTransitionAction);
    event.setInt("local_shot_count", latestStatusLocalShotCount);
    event.setInt("upload_queue_count", latestStatusUploadQueueCount);
    event.setInt("upload_queue_rejected_count", latestStatusUploadQueueRejectedCount);
    event.setString("upload_queue_last_rejected_id", latestStatusUploadQueueLastRejectedId);
    event.setString("upload_queue_last_rejected_record_id", latestStatusUploadQueueLastRejectedRecordId);
    event.setString("upload_queue_last_rejected_error", latestStatusUploadQueueLastRejectedError);
    event.setInt("community_upload_enabled", latestStatusCommunityUploadEnabled ? 1 : 0);
    event.setString("runtime_health_status", latestStatusRuntimeHealthStatus);
    event.setString("runtime_health_summary", latestStatusRuntimeHealthSummary);
    event.setString("runtime_health_warnings_json", latestStatusRuntimeHealthWarningsJson);
    event.setString("runtime_health_waiting_reasons_json", latestStatusRuntimeHealthWaitingReasonsJson);
    event.setString("auto_tuning_diagnostic_steps_json", latestStatusAutoTuningDiagnosticStepsJson);
    event.setString("runtime_health_storage_backend", latestStatusRuntimeHealthStorageBackend);
    event.setInt("runtime_health_storage_available", latestStatusRuntimeHealthStorageAvailable ? 1 : 0);
    event.setInt("runtime_health_upload_configured", latestStatusRuntimeHealthUploadConfigured ? 1 : 0);
    event.setInt("runtime_health_community_upload_requested", latestStatusRuntimeHealthCommunityUploadRequested ? 1 : 0);
    event.setInt("runtime_health_pending_upload_count", latestStatusRuntimeHealthPendingUploadCount);
    event.setInt("runtime_health_failed_upload_count", latestStatusRuntimeHealthFailedUploadCount);
    event.setInt("runtime_health_rejected_upload_count", latestStatusRuntimeHealthRejectedUploadCount);
    if (controller && !wasConverged && latestStatusCPBOLocallyConverged) {
        Settings &settings = controller->getSettings();
        const AutoTuning::Router router(settings.getRLOptimizerConfiguration(), this);
        if (router.routeOffBoardTransport() && router.optimizationActive() && !settings.isRLOnBoardShadowOnly() &&
            !settings.getRLBeanContextId().isEmpty()) {
            settings.setRLOptimizationPaused(true);
            settings.setRLOnBoardTasteLearning(true);
            settings.save(true);
            pluginManager->trigger("rl:restore:state");
            publishOptimizerSettings();
        }
    }
    event.setString("grinder_catalog_search_url", latestStatusGrinderCatalogSearchUrl);
    event.setString("recent_shots_json", latestStatusRecentShotsJson);
    event.setInt("offboard_live_assist_ready", latestStatusLiveAssistReady ? 1 : 0);
    event.setInt("offboard_live_assist_models_loaded", latestStatusLiveAssistModelsLoaded ? 1 : 0);
    event.setString("offboard_live_assist_control_mode", latestStatusLiveAssistControlMode);
    event.setInt("offboard_actor_history_pairs", latestStatusLiveAssistActorHistoryPairs);
    event.setInt("offboard_last_tick_us", latestStatusLiveAssistLastTickUs);
    pluginManager->trigger(event);
}

// This stages the intended setting for the UI, not evidence of physical movement.
bool MQTTPlugin::showIntendedGrinderPosition() {
    if (!controller || fabsf(latestRecommendation.grindDeltaStepsFromCurrent) < 0.001f) {
        return false;
    }

    Settings &settings = controller->getSettings();
    const String activeContextId = settings.getRLGrinderContextId();
    if (activeContextId.isEmpty()) {
        return false;
    }

    JsonDocument contextsDoc(&psramAllocator);
    const DeserializationError error = deserializeJson(contextsDoc, settings.getRLGrinderContextsJson());
    if (error || !contextsDoc.is<JsonArray>()) {
        return false;
    }

    JsonObject activeContext;
    for (JsonObject context : contextsDoc.as<JsonArray>()) {
        if (context["id"].as<String>() == activeContextId) {
            activeContext = context;
            break;
        }
    }
    if (activeContext.isNull()) {
        return false;
    }

    const float projectedRelativeStep = std::clamp(latestRecommendation.projectedRelativeStepFromReference, -10000.0f, 10000.0f);
    activeContext["current_relative_step"] = projectedRelativeStep;
    if (latestRecommendation.projectedAbsoluteStep.has_value()) {
        const float projectedAbsoluteStep = std::clamp(*latestRecommendation.projectedAbsoluteStep, -10000.0f, 10000.0f);
        activeContext["current_absolute_step"] = projectedAbsoluteStep;
        if (!mqttJsonNumber(activeContext["absolute_reference_step"])) {
            activeContext["absolute_reference_step"] = projectedAbsoluteStep - projectedRelativeStep;
        }
        activeContext["grinder_calibration_mode"] = "absolute_display_calibrated";
    } else if (mqttJsonNumber(activeContext["microns_per_step"])) {
        activeContext["grinder_calibration_mode"] = "relative_calibrated";
    }

    String contextsJson;
    serializeJson(contextsDoc, contextsJson);
    settings.setRLGrinderContextsJson(contextsJson);
    settings.save(true);
    return true;
}

void MQTTPlugin::persistRecommendationView() {
    if (!controller || !hasRecommendation) return;
    JsonDocument view(&psramAllocator);
    if (!AutoTuningJsonCodec::writeRecommendation(latestRecommendation, view)) return;
    // Delivery bookkeeping changes on every replay. Persist recipe/status
    // changes only, not a fresh flash write for each shown-count or receipt.
    view["updated_at"] = latestRecommendation.createdAt;
    view["shown_count"] = 0;
    for (const char *key : {"accepted_at", "ignored_at", "edited_at", "used_at", "superseded_at",
                            "apply_acknowledged_at", "apply_status", "apply_error", "reason"}) view.remove(key);
    String json;
    serializeJson(view, json);
    if (json.length() > 4096) return;
    auto &settings = controller->getSettings();
    if (json != settings.getRLSavedRecommendationJson()) {
        settings.setRLSavedRecommendationJson(json);
        settings.save(true);
    }
}

void MQTTPlugin::rememberConfirmedRecipe(Event &event) {
    auto const *confirmed = event.getPayload<AutoTuning::ConfirmedRecipe>();
    if (!confirmed || !controller || controller->isActive()) return;
    auto &settings = controller->getSettings();
    auto *profiles = controller->getProfileManager();
    AutoTuning::TasteGoal goal;
    if (!profiles || !AutoTuning::activeTasteGoal(settings, goal) ||
        !AutoTuning::canRememberRecipe(*confirmed, machineId().c_str(), settings.getRLBeanContextId().c_str(),
            settings.getRLGrinderContextId().c_str(), profiles->getSelectedProfile().id.c_str(), goal,
            settings.getRLRecipeChangedAt())) return;
    JsonDocument contexts(&psramAllocator);
    if (deserializeJson(contexts, settings.getRLGrinderContextsJson()) || !contexts.is<JsonArray>()) return;
    for (JsonObject context : contexts.as<JsonArray>()) {
        if (context["id"].as<String>() != settings.getRLGrinderContextId()) continue;
        auto const &position = confirmed->recipe.grinder;
        const std::optional<float> reference = mqttJsonNumber(context["absolute_reference_step"])
            ? std::optional<float>(context["absolute_reference_step"].as<float>()) : std::nullopt;
        const std::optional<float> calibration = mqttJsonNumber(context["microns_per_step"])
            ? std::optional<float>(context["microns_per_step"].as<float>()) : std::nullopt;
        const bool sameCalibration = calibration.has_value() == position.micronsPerStep.has_value() &&
            (!calibration || std::fabs(*calibration - *position.micronsPerStep) < 0.0001f);
        if (reference != position.absoluteReferenceStep || !sameCalibration ||
            (context["step_direction"] | "higher_is_finer") != position.stepDirection) return;
        context["current_relative_step"] = *position.relativeStepsFromReference;
        if (position.currentAbsoluteStep) context["current_absolute_step"] = *position.currentAbsoluteStep;
        else context.remove("current_absolute_step");
        String json;
        serializeJson(contexts, json);
        settings.setRLGrinderContextsJson(json);
        // This is the reported last recipe, even when it is outside the search
        // range. It does not widen that range or mark a proposal as followed.
        controller->setTargetGrindVolume(*confirmed->recipe.doseTargetG);
        settings.setRLRecipeChangedAt(confirmed->timestamp);
        settings.save(true);
        pluginManager->trigger("rl:recipe:changed");
        if (!settings.isRLRecipeStatePersisted()) {
            event.setInt("recipe_state_retry", 1);
            return;
        }
        publishMachineState("idle", true);
        return;
    }
}

bool MQTTPlugin::applyLatestRecommendation() {
    if (!hasRecommendation || !controller || (!isAutoTuningParticipating() && !restoreBestAuthorized(latestRecommendation)))
        return false;

    String reason;
    if (!validateLatestRecommendation(reason)) {
        ESP_LOGW(LOG_TAG.c_str(), "Refused recommendation apply: %s", reason.c_str());
        clearLatestRecommendationAndNotify();
        return false;
    }

    // Persist the acceptance intent before changing the recipe. The outbox is
    // flushed only after this event handler returns, so the broker never sees
    // an accepted decision before the local mutation has completed.
    if (!publishRecommendationDecision("accepted", true)) {
        ESP_LOGE(LOG_TAG.c_str(), "Refused recommendation apply because acceptance could not be persisted");
        return false;
    }

    // Persistence can yield; validate again immediately before any mutation.
    if (!validateLatestRecommendation(reason)) {
        clearLatestRecommendationAndNotify();
        return false;
    }
    Profile profile = controller->getProfileManager()->getSelectedProfile();
    if (profile.id.c_str() != latestRecommendation.profileId) return false;
    showIntendedGrinderPosition();

    bool doseApplied = false;
    bool yieldApplied = false;
    bool yieldFailed = false;

    if (latestRecommendation.nextDoseG > 0.0f) {
        controller->setTargetGrindVolume(latestRecommendation.nextDoseG);
        doseApplied = canApplyGrindByWeightTarget();
    }

    const bool liveAssist2DOwnsYield =
        latestStatusLiveAssistReady && latestStatusLiveAssistModelsLoaded && !controller->getSettings().isRLOnBoardShadowOnly();
    if (!liveAssist2DOwnsYield && latestRecommendation.targetYieldG > 0.0f && controller->getProfileManager()) {
        if (profile.setFinalVolumetricTarget(latestRecommendation.targetYieldG)) {
            yieldApplied = controller->getProfileManager()->saveProfile(profile);
            yieldFailed = !yieldApplied;
        } else {
            yieldFailed = true;
        }
    } else if (!liveAssist2DOwnsYield && latestRecommendation.targetYieldG > 0.0f) {
        yieldFailed = true;
    }

    auto &settings = controller->getSettings();
    settings.setRLRecipeChangedAt(EpochTime::now());
    settings.save(true);
    pluginManager->trigger("rl:recipe:changed");
    publishRecommendationApply(doseApplied, yieldApplied, yieldFailed);
    latestRecommendation.status = AutoTuning::RecommendationStatus::Accepted;
    persistRecommendationView();
    Event accepted;
    accepted.id = "rl:recommendation:received";
    accepted.setPayload(latestRecommendation);
    pluginManager->trigger(accepted);
    publishMachineState("idle");
    return !yieldFailed;
}

bool MQTTPlugin::ignoreLatestRecommendation() {
    if (!hasRecommendation || !isAutoTuningParticipating())
        return false;
    if (!publishRecommendationDecision("ignored", false)) {
        ESP_LOGE(LOG_TAG.c_str(), "Refused recommendation ignore because the decision could not be persisted");
        return false;
    }
    clearLatestRecommendationAndNotify();
    publishMachineState("idle");
    return true;
}

bool MQTTPlugin::validateLatestRecommendation(String &reason) {
    if (!hasRecommendation || !controller) {
        reason = "no active recommendation";
        return false;
    }
    Settings const &settings = controller->getSettings();
    if (latestRecommendation.mode == AutoTuning::RecommendationMode::RestoreBest &&
        (!restoreBestAuthorized(latestRecommendation) || controller->isActive())) {
        reason = "best-shot restore is no longer authorized or machine is busy";
        return false;
    }
    AutoTuning::TasteGoal goal;
    auto *profiles = controller->getProfileManager();
    if (!profiles || !AutoTuning::activeTasteGoal(settings, goal) ||
        !AutoTuning::recommendationContextMatches(latestRecommendation, machineId().c_str(),
            settings.getRLBeanContextId().c_str(), settings.getRLGrinderContextId().c_str(),
            profiles->getSelectedProfile().id.c_str(), goal)) {
        reason = "recommendation context is no longer active";
        return false;
    }
    if (latestRecommendation.status != AutoTuning::RecommendationStatus::Pending &&
        latestRecommendation.status != AutoTuning::RecommendationStatus::Shown) {
        reason = "recommendation is not actionable";
        return false;
    }
    const EpochTime::Seconds now = EpochTime::now();
    if (latestRecommendation.expiresAt.has_value() && (now < EpochTime::MIN_VALID || *latestRecommendation.expiresAt <= now)) {
        reason = "recommendation has expired";
        return false;
    }
    if (!rebaseRecommendationGrindProjection(latestRecommendation, settings, reason)) {
        return false;
    }
    AutoTuning::RecommendationTargets targets{latestRecommendation.nextDoseG, latestRecommendation.targetYieldG,
                                              latestRecommendation.targetRatio, latestRecommendation.grindDeltaStepsFromCurrent};
    std::string validationReason;
    const bool valid =
        AutoTuning::validateRecommendationTargets(targets, controller->getSettings().getRLRecipeDomain(), validationReason);
    reason = validationReason.c_str();
    return valid;
}

void MQTTPlugin::clearLatestRecommendationAndNotify() {
    clearLatestRecommendation();
    if (!pluginManager) {
        return;
    }
    Event event;
    event.id = "rl:recommendation:cleared";
    pluginManager->trigger(event);
}

void MQTTPlugin::clearLatestRecommendation() {
    hasRecommendation = false;
    latestRecommendation = AutoTuning::Recommendation{};
}

bool MQTTPlugin::publishRecommendationDecision(const char *decision, bool includeEditedFields) {
    if ((!isAutoTuningParticipating() && !restoreBestAuthorized(latestRecommendation)) || latestRecommendation.recommendationId.empty())
        return false;

    JsonDocument doc;
    doc["event_type"] = "recommendation_decision";
    doc["schema_version"] = 1;
    doc["recommendation_id"] = latestRecommendation.recommendationId.c_str();
    doc["decision"] = decision;
    doc["source"] = "gaggimate_mqtt";
    doc["timestamp"] = EpochTime::now();

    JsonObject edited = doc["edited_fields"].to<JsonObject>();
    if (includeEditedFields) {
        edited["next_dose_g"] = latestRecommendation.nextDoseG;
        edited["target_yield_g"] = latestRecommendation.targetYieldG;
    }

    String json;
    serializeJson(doc, json);
    return publish("rl/recommendation/decision", json.c_str(), false, 1, true);
}

void MQTTPlugin::publishRecommendationApply(bool doseApplied, bool yieldApplied, bool yieldFailed) {
    if ((!isAutoTuningParticipating() && !restoreBestAuthorized(latestRecommendation)) || latestRecommendation.recommendationId.empty())
        return;

    const bool grindManual = fabsf(latestRecommendation.grindDeltaStepsFromCurrent) >= 0.001f;
    const bool doseManual = latestRecommendation.nextDoseG > 0.0f && !doseApplied;
    const bool hasManual = grindManual || doseManual;
    const bool hasApplied = doseApplied || yieldApplied;

    const char *status = "manual_required";
    if (yieldFailed && !hasApplied) {
        status = "failed";
    } else if (hasApplied && (hasManual || yieldFailed)) {
        status = "partially_applied";
    } else if (hasApplied) {
        status = "applied";
    }

    JsonDocument doc;
    doc["event_type"] = "recommendation_apply";
    doc["schema_version"] = 1;
    doc["recommendation_id"] = latestRecommendation.recommendationId.c_str();
    doc["machine_id"] = machineId();
    doc["status"] = status;
    doc["source"] = "gaggimate_mqtt";
    doc["timestamp"] = EpochTime::now();

    JsonObject applied = doc["applied_fields"].to<JsonObject>();
    if (doseApplied) {
        applied["next_dose_g"] = latestRecommendation.nextDoseG;
    }
    if (yieldApplied) {
        applied["target_yield_g"] = latestRecommendation.targetYieldG;
        applied["target_ratio"] = latestRecommendation.targetRatio;
    }

    JsonArray manual = doc["manual_fields"].to<JsonArray>();
    if (grindManual) {
        manual.add("projected_relative_step_from_reference");
    }
    if (doseManual) {
        manual.add("next_dose_g");
    }

    JsonObject failed = doc["failed_fields"].to<JsonObject>();
    if (yieldFailed) {
        failed["target_yield_g"] = latestRecommendation.targetYieldG;
    }

    if (yieldFailed && !hasApplied) {
        doc["message"] = "Target yield could not be applied; use the recommendation manually.";
    } else if (hasManual) {
        doc["message"] = "Some recommendation fields require manual action.";
    } else {
        doc["message"] = "Recommendation fields applied.";
    }

    String json;
    serializeJson(doc, json);
    publish("rl/recommendation/apply", json.c_str(), false, 1, true);
}

bool MQTTPlugin::publishShotCorrection(Event const &event) {
    if (!controller || (!isAutoTuningParticipating() && !offBoardCommunityUploadActive()))
        return false;

    AutoTuning::ShotCorrection const *correction = event.getPayload<AutoTuning::ShotCorrection>();
    if (!correction || correction->shotId.empty()) {
        return false;
    }

    JsonDocument doc;
    doc["event_type"] = "shot_correction";
    doc["schema_version"] = 1;
    doc["shot_id"] = correction->shotId.c_str();
    doc["machine_id"] = machineId();
    doc["source"] = correction->source.empty() ? "gaggimate_mqtt" : correction->source.c_str();
    doc["timestamp"] = EpochTime::now();

    if (correction->excludeFromLocalOptimization.has_value()) {
        doc["exclude_from_local_optimization"] = *correction->excludeFromLocalOptimization;
    }
    if (!correction->shotType.empty()) {
        doc["shot_type"] = correction->shotType.c_str();
    }
    if (correction->grindFollowed.has_value()) {
        doc["grind_followed"] = *correction->grindFollowed;
    }
    if (correction->doseFollowed.has_value()) {
        doc["dose_followed"] = *correction->doseFollowed;
    }
    if (correction->yieldFollowed.has_value()) {
        doc["yield_followed"] = *correction->yieldFollowed;
    }
    if (correction->relativeGrindStepsFromReference.has_value()) {
        doc["relative_grind_steps_from_reference"] = *correction->relativeGrindStepsFromReference;
    }
    if (correction->currentAbsoluteStep.has_value()) {
        doc["current_absolute_step"] = *correction->currentAbsoluteStep;
    }
    if (correction->doseInG.has_value()) {
        doc["dose_in_g"] = *correction->doseInG;
    }
    if (correction->targetYieldG.has_value()) {
        doc["target_yield_g"] = *correction->targetYieldG;
    }
    if (correction->beverageOutG.has_value()) {
        doc["beverage_out_g"] = *correction->beverageOutG;
    }
    JsonArray tags = doc["correction_tags"].to<JsonArray>();
    for (std::string const &tag : correction->tags) {
        tags.add(tag.c_str());
    }

    String json;
    serializeJson(doc, json);
    return publish("rl/shot/correction", json.c_str(), false, 1, true);
}

void MQTTPlugin::publishLocalReset(Event const &event) {
    if (!isAutoTuningEnabled())
        return;

    JsonDocument doc;
    doc["event_type"] = "local_reset";
    doc["schema_version"] = 1;
    doc["machine_id"] = machineId();
    doc["scope"] = "all";
    doc["dry_run"] = event.getInt("dry_run") == 1;
    doc["source"] = "gaggimate_mqtt";
    doc["timestamp"] = EpochTime::now();

    String json;
    serializeJson(doc, json);
    publish("rl/local/reset", json.c_str(), false, 1, true);
    clearLatestRecommendationAndNotify();
}

void MQTTPlugin::addUartDiagnostics(JsonDocument &doc) const {
    if (!controller) {
        return;
    }
    const UartDiagnostics diagnostics = controller->getUartDiagnostics();
    doc["uart_remote_error_count"] = diagnostics.remoteErrorCount;
    doc["uart_remote_timeout_count"] = diagnostics.remoteTimeoutCount;
    doc["uart_remote_runaway_count"] = diagnostics.remoteRunawayCount;
    doc["uart_rx_overflow_count"] = diagnostics.remoteRxOverflowCount;
    doc["uart_unknown_command_count"] = diagnostics.remoteUnknownCommandCount;
    doc["uart_queue_drop_count"] = diagnostics.remoteQueueDropCount;
    doc["uart_queue_high_watermark"] = diagnostics.remoteQueueHighWatermark;
    doc["uart_out_command_count"] = diagnostics.remoteOutCommandCount;
    doc["uart_adv_command_count"] = diagnostics.remoteAdvCommandCount;
    doc["uart_ping_command_count"] = diagnostics.remotePingCommandCount;
    doc["uart_valid_command_count"] = diagnostics.remoteValidCommandCount;
    doc["uart_last_command_age_ms"] = diagnostics.remoteLastCommandAgeMs;
    doc["uart_loop_late_count"] = diagnostics.remoteLoopLateCount;
    doc["uart_loop_max_late_ms"] = diagnostics.remoteLoopMaxLateMs;
    doc["uart_last_remote_error_code"] = diagnostics.lastRemoteErrorCode;
    doc["uart_display_tx_drop_count"] = diagnostics.displayTxDropCount;
    doc["uart_display_rx_overflow_count"] = diagnostics.displayRxOverflowCount;
    doc["uart_display_parsed_event_count"] = diagnostics.displayParsedEventCount;
}

bool MQTTPlugin::isAutoTuningEnabled() const {
    if (!controller)
        return false;
    Settings const &settings = controller->getSettings();
    return AutoTuning::Router(settings.getRLOptimizerConfiguration(), this).routeOffBoardTransport();
}

bool MQTTPlugin::restoreBestAuthorized(const AutoTuning::Recommendation &recommendation) const {
    return controller && isAutoTuningEnabled() && AutoTuning::restoreBestRequestMatches(
        recommendation, controller->getSettings().getRLRestoreBestRequestId().c_str()) &&
        recommendation.optimizationRunId == controller->getSettings().getRLRestoreBestRunId().c_str();
}

void MQTTPlugin::failRestoreBest() {
    auto &settings = controller->getSettings();
    if (settings.getRLRestoreBestStatus() != "pending") return;
    settings.setRLRestoreBestStatus("failed");
    settings.save(true);
    pluginManager->trigger("rl:restore:state");
}

void MQTTPlugin::resumeOptimization(Event &event) {
    if (!isAutoTuningEnabled()) {
        return;
    }
    event.setInt("control_persisted", 0);
    if (latestStatusCPBOOptimizationRunId.isEmpty() || controller->isActive()) {
        event.setString("error", "No optimization run is available, or the machine is busy");
        return;
    }
    event.setString("action", "resume_local_exploration");
    event.setString("optimization_run_id", latestStatusCPBOOptimizationRunId);
    event.setString("request_id", String("resume_") + String(esp_random(), HEX) + "_" + String(esp_random(), HEX));
    if (!publishOptimizerControl(event)) {
        event.setString("error", "Unable to queue the resume command");
        return;
    }
    auto &settings = controller->getSettings();
    settings.setRLRestoreBestRequestId("");
    settings.setRLRestoreBestRunId("");
    settings.setRLRestoreBestStatus("");
    settings.setRLOptimizationPaused(false);
    settings.setRLLocalOptimizationEnabled(true);
    settings.setRLOnBoardTasteLearning(false);
    settings.save(true);
    event.setInt("control_persisted", 1);
    pluginManager->trigger("rl:settings:changed");
    pluginManager->trigger("rl:restore:state");
}

void MQTTPlugin::requestRestoreBest(Event &event) {
    if (!controller || !isAutoTuningEnabled()) {
        return;
    }
    event.setInt("control_persisted", 0);
    if (controller->isActive() ||
        latestStatusCPBOOptimizationRunId.isEmpty() || latestStatusCPBOBestShotId.isEmpty()) {
        event.setString("error", "No best shot is available, or the machine is busy");
        return;
    }
    auto &settings = controller->getSettings();
    const String previousId = settings.getRLRestoreBestRequestId();
    const String previousStatus = settings.getRLRestoreBestStatus();
    const String previousRun = settings.getRLRestoreBestRunId();
    String requestId = previousId;
    if (requestId.isEmpty() || previousRun != latestStatusCPBOOptimizationRunId) {
        requestId = String("restore_") + String(esp_random(), HEX) + "_" + String(esp_random(), HEX);
    }
    // Persist explicit authorization before queueing the durable command. A
    // retained restore can never change values without this matching intent.
    settings.setRLRestoreBestRequestId(requestId);
    settings.setRLRestoreBestRunId(latestStatusCPBOOptimizationRunId);
    settings.setRLRestoreBestStatus("pending");
    settings.save(true);
    event.setString("action", "stop_and_restore_best");
    event.setString("optimization_run_id", latestStatusCPBOOptimizationRunId);
    event.setString("request_id", requestId);
    if (!publishOptimizerControl(event)) {
        settings.setRLRestoreBestRequestId(previousId);
        settings.setRLRestoreBestRunId(previousRun);
        settings.setRLRestoreBestStatus(previousStatus);
        settings.save(true);
        event.setString("error", "Unable to save the stop request; please retry");
        return;
    }
    event.setInt("control_persisted", 1);
    clearLatestRecommendationAndNotify();
    pluginManager->trigger("rl:restore:state");
}

bool MQTTPlugin::isAutoTuningParticipating() const {
    if (!controller)
        return false;
    const auto router = AutoTuning::Router(controller->getSettings().getRLOptimizerConfiguration(), this);
    return router.routeOffBoardTransport() && router.acceptActionableRecommendations();
}

bool MQTTPlugin::isTasteLearningParticipating() const {
    if (!controller)
        return false;
    const auto router = AutoTuning::Router(controller->getSettings().getRLOptimizerConfiguration(), this);
    return router.routeOffBoardTransport() && router.acceptPreferenceFeedback();
}

bool MQTTPlugin::offBoardCommunityUploadActive() const {
    if (!controller)
        return false;
    Settings const &settings = controller->getSettings();
#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL)
    if (settings.getRLAutoTuningProviderMode() == AutoTuning::PROVIDER_ON_BOARD) {
        return false;
    }
#endif
    return settings.isRLCommunityUploadEnabled();
}

bool MQTTPlugin::configured() const {
    if (!controller)
        return false;
    Settings const &settings = controller->getSettings();
    const bool offBoardAutoTuning = settings.isRLAutoTuningEnabled() &&
                                    settings.getRLAutoTuningProviderMode() == AutoTuning::PROVIDER_OFF_BOARD;
    const int port = settings.getHomeAssistantPort();
    const bool legacyHomeAssistant = FeatureFlags::legacyHomeAssistantMqtt && settings.isHomeAssistant();
    return (offBoardAutoTuning || offBoardCommunityUploadActive() || legacyHomeAssistant) && !settings.getHomeAssistantIP().isEmpty() && port > 0 &&
           port <= 65535;
}

bool MQTTPlugin::connected() const { return mqttWasConnected.load(std::memory_order_acquire); }

AutoTuning::ShotSubmissionResult
MQTTPlugin::publishShot(AutoTuning::ShotRecord const &shot,
                        AutoTuning::ShotDeliveryAttempt const &attempt) {
    if (!controller || (!offBoardCommunityUploadActive() &&
        !AutoTuning::Router(controller->getSettings().getRLOptimizerConfiguration(), this).routeOffBoardTransport())) {
        return {AutoTuning::ShotSubmissionOutcome::NotConnected,
                "optimizer_transport_disabled"};
    }
    if (!attempt.valid() || attempt.shotId != shot.shotId) {
        return {AutoTuning::ShotSubmissionOutcome::PermanentFailure,
                "invalid_delivery_attempt"};
    }
    if (!connected()) {
        return {AutoTuning::ShotSubmissionOutcome::NotConnected,
                "mqtt_disconnected"};
    }
    JsonDocument document(&psramAllocator);
    if (!AutoTuningJsonCodec::writeShotRecord(shot, document)) {
        return {AutoTuning::ShotSubmissionOutcome::PermanentFailure,
                "shot_serialization_failed"};
    }
    if (!AutoTuningJsonCodec::writeShotDelivery(attempt, document["delivery"].to<JsonObject>())) {
        return {AutoTuning::ShotSubmissionOutcome::PermanentFailure, "invalid_delivery_attempt"};
    }
    const size_t measured = measureJson(document);
    constexpr size_t MQTT_PACKET_HEADROOM = 512;
    if (measured == 0 || measured > MQTT_WRITE_BUFFER_SIZE - MQTT_PACKET_HEADROOM) {
        return {AutoTuning::ShotSubmissionOutcome::PayloadTooLarge,
                "shot_payload_too_large"};
    }
    String payload;
    payload.reserve(measured);
    if (serializeJson(document, payload) != measured) {
        return {AutoTuning::ShotSubmissionOutcome::PermanentFailure,
                "shot_serialization_failed"};
    }
    if (!publish("shot/profile", payload.c_str(), false, 1)) {
        return {AutoTuning::ShotSubmissionOutcome::RetryableFailure,
                "mqtt_submission_queue_full"};
    }
    return {AutoTuning::ShotSubmissionOutcome::Submitted, "submitted"};
}

bool MQTTPlugin::publishLiveShotStarted(AutoTuning::LiveShotStarted const &event) {
    if (!isAutoTuningEnabled() || event.shotId.empty() || event.machineId.empty()) {
        return false;
    }
    {
        std::lock_guard<std::mutex> guard(queueMutex);
        activeLiveShotId_ = event.shotId.c_str();
        lastLiveCommandSeq_ = 0;
        hasLastLiveCommandSeq_ = false;
        liveCommandTickCount_ = 0;
        liveEvents.clear();
        LiveEvent queued;
        queued.kind = LiveEventKind::Started;
        queued.started = event;
        queued.queuedAtMs = millis();
        liveEvents.push_back(std::move(queued));
    }
    if (connectionTaskHandle) {
        xTaskNotifyGive(connectionTaskHandle);
    }
    return true;
}

bool MQTTPlugin::publishLiveShotSample(AutoTuning::LiveShotSample const &event) {
    if (!isAutoTuningEnabled() || event.shotId.empty() || event.machineId.empty()) {
        return false;
    }
    {
        std::lock_guard<std::mutex> guard(queueMutex);
        size_t sampleCount = 0;
        for (auto const &queued : liveEvents) {
            sampleCount += queued.kind == LiveEventKind::Sample ? 1 : 0;
        }
        if (sampleCount >= MAX_LIVE_SAMPLES) {
            auto oldestSample = std::find_if(liveEvents.begin(), liveEvents.end(),
                                             [](LiveEvent const &queued) {
                                                 return queued.kind == LiveEventKind::Sample;
                                             });
            if (oldestSample != liveEvents.end()) {
                liveEvents.erase(oldestSample);
            }
        }
        LiveEvent queued;
        queued.kind = LiveEventKind::Sample;
        queued.sample = event;
        queued.queuedAtMs = millis();
        liveEvents.push_back(std::move(queued));
    }
    if (connectionTaskHandle) {
        xTaskNotifyGive(connectionTaskHandle);
    }
    return true;
}

bool MQTTPlugin::publishLiveShotEnded(AutoTuning::LiveShotEnded const &event) {
    if (!isAutoTuningEnabled() || event.shotId.empty() || event.machineId.empty()) {
        return false;
    }
    {
        std::lock_guard<std::mutex> guard(queueMutex);
        activeLiveShotId_ = "";
        hasLastLiveCommandSeq_ = false;
        LiveEvent queued;
        queued.kind = LiveEventKind::Ended;
        queued.ended = event;
        queued.queuedAtMs = millis();
        liveEvents.push_back(std::move(queued));
    }
    if (connectionTaskHandle) {
        xTaskNotifyGive(connectionTaskHandle);
    }
    return true;
}

bool MQTTPlugin::canApplyGrindByWeightTarget() const {
    if (!controller)
        return false;
    Settings const &settings = controller->getSettings();
    return controller->isGrindVolumetricAvailable() && settings.isVolumetricTarget();
}

String MQTTPlugin::machineTopicId() const {
    String mac = WiFi.macAddress();
    mac.replace(":", "_");
    return mac;
}

String MQTTPlugin::machineId() const { return "gaggimate:" + machineTopicId(); }

String MQTTPlugin::beanContextId() const {
    if (!controller)
        return "";
    return controller->getSettings().getRLBeanContextId();
}

String MQTTPlugin::grinderContextId() const {
    if (!controller)
        return "";
    return controller->getSettings().getRLGrinderContextId();
}

bool MQTTPlugin::localOptimizationEnabled() const {
    if (!controller)
        return false;
    Settings const &settings = controller->getSettings();
    return settings.isRLLocalOptimizationEnabled() && !settings.isRLOptimizationPaused() &&
           !settings.getRLBeanContextId().isEmpty();
}

void MQTTPlugin::setup(Controller *ctrl, PluginManager *pm) {
    this->controller = ctrl;
    this->pluginManager = pm;
    ctrl->setOptimizerTransport(this);
    outboxMutex = xSemaphoreCreateRecursiveMutex();
    recoverDurablePublishes();
    client.onMessage([this](String &topic, String &payload) {
        enqueueInbound(topic, payload);
    });
    // Worker task is started lazily in requestReconnect() once an MQTT broker is enabled.

    pm->on("settings:changed", [this](Event const &) { requestReconnect(); });

    pm->on("rl:preference", [this](Event &event) {
        if (!isAutoTuningEnabled()) {
            return;
        }
        if (!isTasteLearningParticipating()) {
            event.setInt("decision_persisted", 0);
            return;
        }
        AutoTuning::PreferenceFeedback const *preference = event.getPayload<AutoTuning::PreferenceFeedback>();
        if (!preference || preference->installId.empty() || preference->optimizationRunId.empty() ||
            preference->newShotId.empty() || preference->anchorShotId.empty() ||
            preference->newShotId == preference->anchorShotId || preference->comparisonMode == AutoTuning::ComparisonMode::None ||
            !preference->tasteGoal.valid() || preference->installId.size() > 160 || preference->optimizationRunId.size() > 256 ||
            preference->newShotId.size() > 256 || preference->anchorShotId.size() > 256) {
            ESP_LOGW("MQTTPlugin", "Rejected invalid CPBO preference event");
            event.setInt("decision_persisted", 0);
            return;
        }

        JsonDocument doc;
        doc["event_type"] = "preference_feedback";
        doc["schema_version"] = 1;
        doc["optimization_run_id"] = preference->optimizationRunId.c_str();
        doc["new_shot_id"] = preference->newShotId.c_str();
        doc["anchor_shot_id"] = preference->anchorShotId.c_str();
        doc["label"] = AutoTuning::preferenceLabelKey(preference->label);
        doc["comparison_mode"] = AutoTuning::comparisonModeKey(preference->comparisonMode);
        AutoTuning::writeTasteGoal(preference->tasteGoal, doc["taste_goal"].to<JsonObject>());
        doc["install_id"] = preference->installId.c_str();
        doc["machine_id"] = machineId();
        doc["timestamp"] = EpochTime::now();
        doc["source"] = "gaggimate_mqtt";

        String json;
        serializeJson(doc, json);
        event.setInt("decision_persisted", publish("rl/preference", json.c_str(), false, 1, true) ? 1 : 0);
    });

    pm->on("rl:recommendation:apply", [this](Event &event) {
        if (!isAutoTuningEnabled()) {
            return;
        }
        if (event.getString("recommendation_id") == latestRecommendation.recommendationId.c_str()) {
            event.setInt("decision_persisted", applyLatestRecommendation() ? 1 : 0);
        }
    });

    pm->on("rl:recommendation:ignore", [this](Event &event) {
        if (!isAutoTuningEnabled()) {
            return;
        }
        if (event.getString("recommendation_id") == latestRecommendation.recommendationId.c_str()) {
            event.setInt("decision_persisted", ignoreLatestRecommendation() ? 1 : 0);
        }
    });

    pm->on("rl:shot:correction", [this](Event &event) {
        if (!isAutoTuningEnabled() && !offBoardCommunityUploadActive()) {
            return;
        }
        event.setInt("optimizer_persisted", publishShotCorrection(event) ? 1 : 0);
    });

    pm->on("rl:local:reset", [this](Event const &event) {
        if (!isAutoTuningEnabled()) {
            return;
        }
        publishLocalReset(event);
    });

    pm->on("rl:settings:changed", [this](Event const &event) {
        String reason;
        if (hasRecommendation &&
            (event.getInt("optimizer_configuration_changed") > 0 || !isAutoTuningParticipating() ||
             !validateLatestRecommendation(reason))) {
            clearLatestRecommendationAndNotify();
        }
        requestReconnect();
        if (isAutoTuningEnabled()) {
            publishOptimizerSettings();
            publishMachineState("idle", true);
        }
    });

    pm->on("rl:optimization:resume-exploration", [this](Event &event) { resumeOptimization(event); });

    pm->on("rl:recipe:confirmed", [this](Event &event) { rememberConfirmedRecipe(event); });

    pm->on("rl:optimization:stop-best", [this](Event &event) { requestRestoreBest(event); });

    pm->on("rl:optimization:control", [this](Event &event) {
        if (!isAutoTuningEnabled()) {
            return;
        }
        event.setInt("control_persisted", publishOptimizerControl(event) ? 1 : 0);
    });

    pm->on("rl:onboard:clear-taste-history", [this](Event const &) {
        if (!controller || !isAutoTuningEnabled()) {
            return;
        }
        const String activeBean = beanContextId();
        if (activeBean.isEmpty()) {
            return;
        }
        Event ctrlEv;
        ctrlEv.id = "rl:optimization:control";
        ctrlEv.setString("action", "clear_taste_history");
        ctrlEv.setString("optimization_run_id", String("stage2_taste:") + activeBean);
        ctrlEv.setString("bean_context_id", activeBean);
        ctrlEv.setString("request_id",
                         String("clear_taste_") + String(esp_random(), HEX) + "_" + String(esp_random(), HEX));
        if (publishOptimizerControl(ctrlEv)) {
            latestStatusLiveAssistActorHistoryPairs = 0;
        }
    });

    const auto profileChanged = [this](Event const &) {
        AutoTuning::TasteGoal goal;
        auto *profiles = controller->getProfileManager();
        const Settings &settings = controller->getSettings();
        // Context invalidation must not rebase or otherwise mutate an apply in progress.
        if (hasRecommendation && (!profiles || !AutoTuning::activeTasteGoal(settings, goal) ||
            !AutoTuning::recommendationContextMatches(latestRecommendation, machineId().c_str(),
                settings.getRLBeanContextId().c_str(), settings.getRLGrinderContextId().c_str(),
                profiles->getSelectedProfile().id.c_str(), goal))) clearLatestRecommendationAndNotify();
        if (isAutoTuningEnabled()) {
            publishMachineState("idle", true);
        }
    };
    pm->on("profiles:profile:select", profileChanged);
    pm->on("profiles:profile:save", profileChanged);

    pm->on("rl:taste-goal:changed", [this](Event const &) {
        if (!isAutoTuningEnabled()) {
            if (hasRecommendation) {
                clearLatestRecommendation();
            }
            return;
        }
        clearLatestRecommendation();
        Event cleared;
        cleared.id = "rl:recommendation:cleared";
        pluginManager->trigger(cleared);
        publishOptimizerSettings();
        publishMachineState("idle", true);
    });

    pm->on("rl:status:refresh", [this](Event const &) {
        if (!isAutoTuningEnabled()) {
            return;
        }
        publishOptimizerSettings();
        publishMachineState("idle", true);
    });

    pm->on("controller:wifi:connect", [this, ctrl](const Event &) { connect(ctrl); });

#if GAGGIMATE_ENABLE_LEGACY_HOME_ASSISTANT_MQTT
    pm->on("boiler:currentTemperature:change", [this](Event const &event) {
        pendingTemperature.store(event.getFloat("value"), std::memory_order_relaxed);
        temperaturePublishPending.store(true, std::memory_order_release);
    });

    pm->on("boiler:targetTemperature:change", [this](Event const &event) {
        pendingTargetTemperature.store(event.getFloat("value"), std::memory_order_relaxed);
        targetTemperaturePublishPending.store(true, std::memory_order_release);
    });
#endif

    pm->on("controller:mode:change", [this](Event const &event) {
        const int newMode = event.getInt("value");
#if GAGGIMATE_ENABLE_LEGACY_HOME_ASSISTANT_MQTT
        pendingMode.store(newMode, std::memory_order_release);
#endif
        pendingMachineState.store(newMode == MODE_STANDBY ? PendingMachineState::Standby : PendingMachineState::Idle,
                                  std::memory_order_release);
    });

    pm->on("controller:brew:start", [this](Event const &) {
#if GAGGIMATE_ENABLE_LEGACY_HOME_ASSISTANT_MQTT
        pendingBrewState.store(1, std::memory_order_release);
#endif
        pendingMachineState.store(PendingMachineState::Brewing, std::memory_order_release);
    });

    pm->on("controller:brew:end", [this](Event const &) {
#if GAGGIMATE_ENABLE_LEGACY_HOME_ASSISTANT_MQTT
        pendingBrewState.store(0, std::memory_order_release);
#endif
        {
            std::lock_guard<std::mutex> guard(queueMutex);
            activeLiveShotId_ = "";
            hasLastLiveCommandSeq_ = false;
        }
        pendingMachineState.store(PendingMachineState::Idle, std::memory_order_release);
    });
}
