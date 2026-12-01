#include "CommunityUploadQueue.h"

#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL) && !defined(GAGGIMATE_SIM)

#include "CommunityPayloadValidator.h"
#include <display/util/AtomicFile.h>
#include <display/util/LittleFSUtil.h>
#include <display/core/StorageCoordinator.h>

#include <ArduinoJson.h>
#include <LittleFS.h>
#include <algorithm>
#include <array>
#include <display/core/AutoTuningModels.h>
#include <display/core/EpochTime.h>
#include <display/util/PsramAllocator.h>
#include <display/util/PsramStlAllocator.h>
#include <vector>

namespace {

constexpr const char *QUEUE_DIR = "/rlu2";
constexpr size_t MAX_QUEUE_ITEMS = 24;
constexpr size_t MAX_QUEUE_BYTES = 384 * 1024;
constexpr size_t MAX_QUEUE_FILE_ID_LENGTH = 54;

struct QueueLock {
    SemaphoreHandle_t mutex;
    bool locked;

    explicit QueueLock(SemaphoreHandle_t value)
        : mutex(value), locked(value && xSemaphoreTakeRecursive(value, portMAX_DELAY) == pdTRUE) {}

    ~QueueLock() {
        if (locked) {
            xSemaphoreGiveRecursive(mutex);
        }
    }
};

struct TryQueueLock {
    SemaphoreHandle_t mutex;
    bool locked;

    explicit TryQueueLock(SemaphoreHandle_t value)
        : mutex(value), locked(value && xSemaphoreTakeRecursive(value, 0) == pdTRUE) {}

    ~TryQueueLock() {
        if (locked) {
            xSemaphoreGiveRecursive(mutex);
        }
    }
};

static String safeIdentifier(String value, size_t maxLength = 220) {
    value.trim();
    String output;
    output.reserve(std::min(value.length(), maxLength));
    for (size_t index = 0; index < value.length() && output.length() < maxLength; ++index) {
        const char character = value.charAt(index);
        const bool valid = (character >= 'A' && character <= 'Z') || (character >= 'a' && character <= 'z') ||
                           (character >= '0' && character <= '9') || character == '_' || character == '-' || character == '.' ||
                           character == ':' || character == '@';
        output += valid ? character : '_';
    }
    return output.isEmpty() ? "record" : output;
}

static String canonicalPath(const String &uploadId) {
    return String(QUEUE_DIR) + "/" + safeIdentifier(uploadId, MAX_QUEUE_FILE_ID_LENGTH) + ".upl";
}

static String legacyJsonPath(const String &uploadId) {
    return String(QUEUE_DIR) + "/" + safeIdentifier(uploadId, MAX_QUEUE_FILE_ID_LENGTH) + ".json";
}

static bool isQueuePath(const String &path) { return path.endsWith(".upl") || path.endsWith(".json"); }

static bool isTemporaryQueuePath(const String &path) { return path.endsWith(".upl.tmp") || path.endsWith(".json.tmp"); }

static bool isBackupQueuePath(const String &path) { return path.endsWith(".upl.bak") || path.endsWith(".json.bak"); }

static bool jsonNumber(JsonVariantConst value) {
    return !value.is<bool>() &&
           (value.is<int>() || value.is<long>() || value.is<float>() || value.is<double>());
}

static bool listRegularPaths(const char *directory, std::vector<String> &paths,
                             StorageCoordinator::FlashLease &flashLease) {
    StorageCoordinator::instance().assertFlashLease();
    if (!LittleFSUtil::existsQuietly(directory)) {
        return false;
    }
    File root = LittleFS.open(directory);
    if (!root || !root.isDirectory()) {
        return false;
    }
    File file = root.openNextFile();
    size_t scanned = 0;
    while (file) {
        const String path = LittleFSUtil::pathFromEntry(directory, file.name());
        const bool regularFile = !file.isDirectory();
        file.close();
        if (regularFile) {
            paths.push_back(path);
        }
        if (++scanned % 8 == 0) {
            flashLease.checkpoint();
        }
        file = root.openNextFile();
    }
    root.close();
    return true;
}

static const char *statusKey(CommunityUploadQueue::Status status) {
    switch (status) {
    case CommunityUploadQueue::Status::Failed:
        return "failed";
    case CommunityUploadQueue::Status::Rejected:
        return "rejected";
    case CommunityUploadQueue::Status::Pending:
    default:
        return "pending";
    }
}

static CommunityUploadQueue::Status statusFromKey(const String &status) {
    if (status == "failed") {
        return CommunityUploadQueue::Status::Failed;
    }
    if (status == "rejected") {
        return CommunityUploadQueue::Status::Rejected;
    }
    return CommunityUploadQueue::Status::Pending;
}

static bool jsonEpoch(JsonVariantConst value, std::int64_t &output) {
    if (value.is<bool>() || !value.is<std::int64_t>()) {
        return false;
    }
    output = value.as<std::int64_t>();
    return true;
}

static std::int64_t jsonEpochOrZero(JsonVariantConst value) {
    std::int64_t parsed = 0;
    return jsonEpoch(value, parsed) ? parsed : 0;
}

static std::optional<bool> optionalBool(JsonVariantConst value) {
    return value.is<bool>() ? std::optional<bool>(value.as<bool>()) : std::nullopt;
}

} // namespace

CommunityUploadQueue::~CommunityUploadQueue() {
    if (mutex) {
        vSemaphoreDelete(mutex);
    }
}

bool CommunityUploadQueue::begin() {
    if (!mutex) {
        mutex = xSemaphoreCreateRecursiveMutex();
    }
    QueueLock lock(mutex);
    if (!lock.locked) {
        return false;
    }
    auto flashLease = StorageCoordinator::instance().acquireFlash();
    return ensureDirectoryUnlocked(flashLease);
}

bool CommunityUploadQueue::storageAvailable() const {
    QueueLock lock(mutex);
    if (!lock.locked) {
        return false;
    }
    auto flashLease = StorageCoordinator::instance().acquireFlash();
    return ensureDirectoryUnlocked(flashLease);
}

bool CommunityUploadQueue::ensureDirectoryUnlocked(
    StorageCoordinator::FlashLease &flashLease) const {
    (void)flashLease;
    StorageCoordinator::instance().assertFlashLease();
    if (LittleFSUtil::existsQuietly(QUEUE_DIR)) {
        return true;
    }
    return LittleFS.mkdir(QUEUE_DIR);
}

void CommunityUploadQueue::recover() {
    QueueLock lock(mutex);
    if (!lock.locked) {
        return;
    }
    auto flashLease = StorageCoordinator::instance().acquireFlash();
    if (!ensureDirectoryUnlocked(flashLease)) {
        return;
    }

    std::vector<String> paths;
    if (!listRegularPaths(QUEUE_DIR, paths, flashLease)) {
        return;
    }
    std::vector<String> temporaryPaths;
    std::vector<String> backupPaths;
    for (const String &path : paths) {
        if (isTemporaryQueuePath(path)) {
            temporaryPaths.push_back(path);
        } else if (isBackupQueuePath(path)) {
            backupPaths.push_back(path);
        }
    }

    for (const String &temporaryPath : temporaryPaths) {
        Item pending;
        String payload;
        const String finalPath = temporaryPath.substring(0, temporaryPath.length() - 4);
        const bool valid =
            readItemUnlocked(temporaryPath, pending, flashLease, &payload) &&
            !payload.isEmpty();
        AtomicFile::recoverPending(finalPath, valid);
        flashLease.checkpoint();
    }
    for (const String &backup : backupPaths) {
        const String finalPath = backup.substring(0, backup.length() - 4);
        if (LittleFSUtil::existsQuietly(finalPath)) {
            AtomicFile::discardBackup(finalPath);
        } else {
            AtomicFile::restoreBackup(finalPath);
        }
        flashLease.checkpoint();
    }
}

bool CommunityUploadQueue::readItemUnlocked(
    const String &path, Item &item, StorageCoordinator::FlashLease &flashLease,
    String *payloadJson) const {
    StorageCoordinator::instance().assertFlashLease();
    File file = LittleFS.open(path, FILE_READ);
    if (!file) {
        return false;
    }
    const String metadataLine = file.readStringUntil('\n');
    if (metadataLine.length() > 2048) {
        file.close();
        return false;
    }
    JsonDocument metadata(&psramAllocator);
    if (deserializeJson(metadata, metadataLine) || !metadata.is<JsonObject>()) {
        file.close();
        return false;
    }

    item.path = path;
    item.uploadId = metadata["upload_id"].as<String>();
    item.recordType = metadata["record_type"].as<String>();
    item.recordId = metadata["record_id"].as<String>();
    item.status = statusFromKey(metadata["status"].as<String>());
    item.endpoint = metadata["endpoint"].as<String>();
    item.createdAt = jsonEpochOrZero(metadata["created_at"]);
    item.nextRetryAt = jsonEpochOrZero(metadata["next_retry_at"]);
    item.attemptCount = metadata["attempt_count"] | 0;
    item.bytes = file.size();
    if (payloadJson) {
        const size_t payloadBytes =
            file.size() > file.position() ? file.size() - file.position() : 0;
        if (payloadBytes > CommunityPayloadValidator::MAX_PAYLOAD_BYTES) {
            file.close();
            return false;
        }
        payloadJson->remove(0);
        payloadJson->reserve(payloadBytes);
        auto bufferStorage = makePsramUnique<std::array<std::uint8_t, StorageCoordinator::MAX_FLASH_QUANTUM_BYTES>>();
        auto &buffer = *bufferStorage;
        size_t remaining = payloadBytes;
        while (remaining > 0) {
            const size_t requested = std::min(buffer.size(), remaining);
            const size_t read = file.read(buffer.data(), requested);
            if (read == 0 ||
                !payloadJson->concat(
                    reinterpret_cast<const char *>(buffer.data()), read)) {
                file.close();
                return false;
            }
            remaining -= read;
            if (remaining > 0) {
                flashLease.checkpoint();
            }
        }
    }
    file.close();
    return !item.uploadId.isEmpty() && !item.recordType.isEmpty() && !item.recordId.isEmpty();
}

bool CommunityUploadQueue::writeItemUnlocked(
    const Item &item, const String &payloadJson,
    StorageCoordinator::FlashLease &flashLease) const {
    StorageCoordinator::instance().assertFlashLease();
    JsonDocument metadata(&psramAllocator);
    metadata["upload_id"] = item.uploadId;
    metadata["record_type"] = item.recordType;
    metadata["record_id"] = item.recordId;
    metadata["status"] = statusKey(item.status);
    metadata["endpoint"] = item.endpoint;
    metadata["created_at"] = item.createdAt;
    metadata["next_retry_at"] = item.nextRetryAt;
    metadata["attempt_count"] = item.attemptCount;

    String metadataJson;
    serializeJson(metadata, metadataJson);
    const String temporaryPath = AtomicFile::temporaryPath(item.path);
    if (!LittleFSUtil::removeIfExists(temporaryPath)) {
        return false;
    }
    File file = LittleFS.open(temporaryPath, FILE_WRITE);
    if (!file) {
        return false;
    }
    const size_t metadataBytes = file.println(metadataJson);
    size_t payloadBytes = 0;
    while (payloadBytes < payloadJson.length()) {
        const size_t chunk =
            std::min(StorageCoordinator::MAX_FLASH_QUANTUM_BYTES,
                     payloadJson.length() - payloadBytes);
        const size_t written = file.write(
            reinterpret_cast<const std::uint8_t *>(payloadJson.c_str()) +
                payloadBytes,
            chunk);
        if (written != chunk) {
            file.close();
            LittleFSUtil::removeIfExists(temporaryPath);
            return false;
        }
        payloadBytes += written;
        if (payloadBytes < payloadJson.length()) {
            flashLease.checkpoint();
        }
    }
    file.flush();
    file.close();
    if (metadataBytes == 0 || payloadBytes != payloadJson.length()) {
        LittleFSUtil::removeIfExists(temporaryPath);
        return false;
    }

    Item verification;
    String verifiedPayload;
    if (!readItemUnlocked(temporaryPath, verification, flashLease,
                          &verifiedPayload) ||
        verifiedPayload != payloadJson ||
        verification.uploadId != item.uploadId) {
        LittleFSUtil::removeIfExists(temporaryPath);
        return false;
    }
    return AtomicFile::commit(item.path);
}

bool CommunityUploadQueue::removeRecordUnlocked(
    const String &recordType, const String &recordId,
    StorageCoordinator::FlashLease &flashLease, const String &exceptPath) {
    if (!ensureDirectoryUnlocked(flashLease)) {
        return false;
    }
    std::vector<String> paths;
    if (!listRegularPaths(QUEUE_DIR, paths, flashLease)) {
        return false;
    }
    std::vector<String> matchingPaths;
    for (const String &path : paths) {
        if (isQueuePath(path) && path != exceptPath) {
            Item item;
            if (readItemUnlocked(path, item, flashLease) &&
                item.recordType == recordType && item.recordId == recordId) {
                matchingPaths.push_back(path);
            }
            flashLease.checkpoint();
        }
    }

    bool removed = true;
    for (const String &path : matchingPaths) {
        removed = LittleFS.remove(path) && removed;
        flashLease.checkpoint();
    }
    return removed;
}

bool CommunityUploadQueue::enqueue(const String &uploadId, const String &recordType, const String &recordId,
                                   const String &payloadJson, const String &endpoint, std::int64_t createdAt,
                                   std::int64_t nextRetryAt, bool replaceRecord) {
    QueueLock lock(mutex);
    if (!lock.locked) {
        return false;
    }
    auto flashLease = StorageCoordinator::instance().acquireFlash();
    if (!ensureDirectoryUnlocked(flashLease) || uploadId.isEmpty() || recordType.isEmpty() || recordId.isEmpty() ||
        payloadJson.isEmpty() || payloadJson.length() > CommunityPayloadValidator::MAX_PAYLOAD_BYTES) {
        return false;
    }

    const String path = canonicalPath(uploadId);
    const String legacyPath = legacyJsonPath(uploadId);
    const String existingPath = LittleFSUtil::existsQuietly(path)
                                    ? path
                                    : (LittleFSUtil::existsQuietly(legacyPath) ? legacyPath : String());
    if (!existingPath.isEmpty()) {
        Item existing;
        if (!readItemUnlocked(existingPath, existing, flashLease) ||
            existing.uploadId != uploadId || existing.recordType != recordType ||
            existing.recordId != recordId) {
            return false;
        }
        return (!replaceRecord ||
                removeRecordUnlocked(recordType, recordId, flashLease,
                                     existingPath)) &&
               pruneUnlocked(flashLease);
    }

    Item item;
    item.path = path;
    item.uploadId = uploadId;
    item.recordType = recordType;
    item.recordId = recordId;
    item.endpoint = endpoint;
    item.createdAt = createdAt;
    item.nextRetryAt = nextRetryAt;
    if (!writeItemUnlocked(item, payloadJson, flashLease)) {
        return false;
    }
    if (replaceRecord &&
        !removeRecordUnlocked(recordType, recordId, flashLease, path)) {
        return false;
    }
    if (pruneUnlocked(flashLease)) {
        return true;
    }
    if (!replaceRecord) {
        LittleFS.remove(path);
    }
    return false;
}

bool CommunityUploadQueue::patchShotCorrection(const String &shotId, AutoTuning::ShotCorrection const &correction,
                                               std::int64_t updatedAt, std::int64_t nextRetryAt) {
    QueueLock lock(mutex);
    if (!lock.locked) {
        return false;
    }
    auto flashLease = StorageCoordinator::instance().acquireFlash();
    const bool hasCorrection = correction.grindFollowed.has_value() || correction.doseFollowed.has_value() ||
                               correction.yieldFollowed.has_value() || correction.relativeGrindStepsFromReference.has_value() ||
                               correction.currentAbsoluteStep.has_value() || correction.doseInG.has_value() ||
                               correction.targetYieldG.has_value() || correction.beverageOutG.has_value();
    if (!ensureDirectoryUnlocked(flashLease) || !hasCorrection) {
        return false;
    }

    std::vector<String> paths;
    if (!listRegularPaths(QUEUE_DIR, paths, flashLease)) {
        return false;
    }
    bool patched = false;
    for (const String &path : paths) {
        Item item;
        String payloadJson;
        if (isQueuePath(path) &&
            readItemUnlocked(path, item, flashLease, &payloadJson) &&
            item.recordType == "shot" &&
            item.recordId == shotId) {
            JsonDocument document(&psramAllocator);
            if (!deserializeJson(document, payloadJson) && document.is<JsonObject>()) {
                JsonObject payload = document.as<JsonObject>();
                std::optional<bool> storedGrind = optionalBool(payload["grind_followed"]);
                std::optional<bool> storedDose = optionalBool(payload["dose_followed"]);
                std::optional<bool> storedYield = optionalBool(payload["yield_followed"]);
                if (correction.grindFollowed.has_value()) {
                    payload["grind_followed"] = *correction.grindFollowed;
                    storedGrind = *correction.grindFollowed;
                }
                if (correction.doseFollowed.has_value()) {
                    payload["dose_followed"] = *correction.doseFollowed;
                    storedDose = *correction.doseFollowed;
                }
                if (correction.yieldFollowed.has_value()) {
                    payload["yield_followed"] = *correction.yieldFollowed;
                    storedYield = *correction.yieldFollowed;
                }
                if (correction.relativeGrindStepsFromReference.has_value()) {
                    const float relative = *correction.relativeGrindStepsFromReference;
                    payload["relative_grind_steps_from_reference"] = relative;
                    if (jsonNumber(payload["absolute_reference_step"])) {
                        payload["current_absolute_step"] = payload["absolute_reference_step"].as<float>() + relative;
                    }
                    if (jsonNumber(payload["microns_per_step"])) {
                        const char *direction = payload["step_direction"] | "higher_is_finer";
                        const float directionSign = String(direction) == "higher_is_finer" ? 1.0f : -1.0f;
                        payload["relative_grind_um_from_reference"] =
                            relative * payload["microns_per_step"].as<float>() * directionSign;
                    }
                    payload["grind_observed"] = true;
                } else if (correction.currentAbsoluteStep.has_value()) {
                    payload["current_absolute_step"] = *correction.currentAbsoluteStep;
                    if (jsonNumber(payload["absolute_reference_step"])) {
                        const float relative = *correction.currentAbsoluteStep - payload["absolute_reference_step"].as<float>();
                        payload["relative_grind_steps_from_reference"] = relative;
                        if (jsonNumber(payload["microns_per_step"])) {
                            const char *direction = payload["step_direction"] | "higher_is_finer";
                            const float directionSign = String(direction) == "higher_is_finer" ? 1.0f : -1.0f;
                            payload["relative_grind_um_from_reference"] =
                                relative * payload["microns_per_step"].as<float>() * directionSign;
                        }
                    }
                    payload["grind_observed"] = true;
                }
                if (correction.doseInG.has_value()) {
                    payload["dose_in_g"] = *correction.doseInG;
                    payload["dose_target_g"] = *correction.doseInG;
                    payload["dose_observed"] = true;
                    payload.remove("dose_target_confirmed");
                }
                if (correction.targetYieldG.has_value()) {
                    payload["target_yield_g"] = *correction.targetYieldG;
                }
                if (correction.beverageOutG.has_value()) {
                    payload["beverage_out_g"] = *correction.beverageOutG;
                    payload["beverage_out_observation"] = "user_corrected";
                }
                if (jsonNumber(payload["dose_target_g"]) && payload["dose_target_g"].as<float>() > 0.0f &&
                    jsonNumber(payload["target_yield_g"])) {
                    payload["target_ratio"] =
                        payload["target_yield_g"].as<float>() / payload["dose_target_g"].as<float>();
                }
                if (jsonNumber(payload["dose_in_g"]) && payload["dose_in_g"].as<float>() > 0.0f &&
                    jsonNumber(payload["beverage_out_g"])) {
                    payload["brew_ratio"] = payload["beverage_out_g"].as<float>() / payload["dose_in_g"].as<float>();
                }
                const AutoTuning::FollowThroughStatus followThrough =
                    AutoTuning::deriveFollowThrough(storedGrind, storedDose, storedYield);
                if (followThrough == AutoTuning::FollowThroughStatus::Unknown) {
                    payload.remove("recommendation_followed");
                } else {
                    payload["recommendation_followed"] = AutoTuning::followThroughStatusKey(followThrough);
                }
                payload["updated_at"] = updatedAt;
                String updatedPayload;
                serializeJson(document, updatedPayload);
                item.status = Status::Pending;
                item.nextRetryAt = nextRetryAt;
                item.attemptCount = 0;
                patched =
                    writeItemUnlocked(item, updatedPayload, flashLease);
                break;
            }
        }
        flashLease.checkpoint();
    }
    return patched;
}

bool CommunityUploadQueue::selectReady(const String &endpoint, std::int64_t now, Item &item, String &payloadJson) const {
    QueueLock lock(mutex);
    if (!lock.locked) {
        return false;
    }
    auto flashLease = StorageCoordinator::instance().acquireFlash();
    if (!ensureDirectoryUnlocked(flashLease)) {
        return false;
    }
    std::vector<String> paths;
    if (!listRegularPaths(QUEUE_DIR, paths, flashLease)) {
        return false;
    }

    bool found = false;
    for (const String &path : paths) {
        Item candidate;
        if (isQueuePath(path) &&
            readItemUnlocked(path, candidate, flashLease) &&
            (endpoint.isEmpty() || candidate.endpoint == endpoint) &&
            (candidate.status == Status::Pending || candidate.status == Status::Failed) && candidate.nextRetryAt <= now &&
            (!found || candidate.createdAt < item.createdAt)) {
            item = candidate;
            found = true;
        }
        flashLease.checkpoint();
    }
    return found &&
           readItemUnlocked(item.path, item, flashLease, &payloadJson);
}

CommunityUploadQueue::MutationResult CommunityUploadQueue::replaceIfCurrent(Item const &expected, const String &expectedPayload,
                                                                            Item replacement, const String &replacementPayload) {
    QueueLock lock(mutex);
    if (!lock.locked) {
        return MutationResult::Failed;
    }
    auto flashLease = StorageCoordinator::instance().acquireFlash();
    Item current;
    String currentPayload;
    if (!readItemUnlocked(expected.path, current, flashLease,
                          &currentPayload)) {
        return MutationResult::Stale;
    }
    if (current.uploadId != expected.uploadId || currentPayload != expectedPayload) {
        return MutationResult::Stale;
    }
    replacement.path = expected.path;
    return writeItemUnlocked(replacement, replacementPayload, flashLease)
               ? MutationResult::Applied
               : MutationResult::Failed;
}

CommunityUploadQueue::MutationResult CommunityUploadQueue::removeIfCurrent(Item const &expected, const String &expectedPayload) {
    QueueLock lock(mutex);
    if (!lock.locked) {
        return MutationResult::Failed;
    }
    auto flashLease = StorageCoordinator::instance().acquireFlash();
    Item current;
    String currentPayload;
    if (!readItemUnlocked(expected.path, current, flashLease,
                          &currentPayload)) {
        return MutationResult::Stale;
    }
    if (current.uploadId != expected.uploadId || currentPayload != expectedPayload) {
        return MutationResult::Stale;
    }
    return LittleFS.remove(expected.path) ? MutationResult::Applied : MutationResult::Failed;
}

CommunityUploadQueue::Stats CommunityUploadQueue::stats() const {
    QueueLock lock(mutex);
    Stats result;
    if (!lock.locked) {
        return result;
    }
    auto flashLease = StorageCoordinator::instance().acquireFlash();
    if (!ensureDirectoryUnlocked(flashLease)) {
        return result;
    }
    std::vector<String> paths;
    if (!listRegularPaths(QUEUE_DIR, paths, flashLease)) {
        return result;
    }
    for (const String &path : paths) {
        Item item;
        if (isQueuePath(path) &&
            readItemUnlocked(path, item, flashLease)) {
            result.bytes += item.bytes;
            if (item.status == Status::Failed) {
                ++result.failed;
            } else if (item.status == Status::Rejected) {
                ++result.rejected;
            } else {
                ++result.pending;
            }
        }
        flashLease.checkpoint();
    }
    return result;
}

bool CommunityUploadQueue::trySnapshot(Stats &outStats, bool &outAvailable) const {
    outStats = Stats{};
    outAvailable = false;
    TryQueueLock lock(mutex);
    if (!lock.locked) {
        return false;
    }
    auto &storage = StorageCoordinator::instance();
    auto flashLease = storage.tryAcquireFlash();
    if (!flashLease) {
        return false;
    }
    if (!ensureDirectoryUnlocked(flashLease)) {
        return true;
    }
    outAvailable = true;
    if (!LittleFSUtil::existsQuietly(QUEUE_DIR)) {
        return true;
    }
    File root = LittleFS.open(QUEUE_DIR);
    if (!root || !root.isDirectory()) {
        return true;
    }
    std::vector<String> paths;
    File file = root.openNextFile();
    while (file) {
        if (storage.processPending() || storage.processActive()) {
            file.close();
            root.close();
            return false;
        }
        const String path = LittleFSUtil::pathFromEntry(QUEUE_DIR, file.name());
        const bool regularFile = !file.isDirectory();
        file.close();
        if (regularFile && isQueuePath(path)) {
            paths.push_back(path);
        }
        file = root.openNextFile();
    }
    root.close();
    for (const String &path : paths) {
        if (storage.processPending() || storage.processActive()) {
            return false;
        }
        Item item;
        if (readItemUnlocked(path, item, flashLease)) {
            outStats.bytes += item.bytes;
            if (item.status == Status::Failed) {
                ++outStats.failed;
            } else if (item.status == Status::Rejected) {
                ++outStats.rejected;
            } else {
                ++outStats.pending;
            }
        }
    }
    return true;
}

bool CommunityUploadQueue::discardMismatched(const String &endpoint, bool hasCredentials, const String &installId) {
    QueueLock lock(mutex);
    if (!lock.locked) {
        return false;
    }
    auto flashLease = StorageCoordinator::instance().acquireFlash();
    if (!ensureDirectoryUnlocked(flashLease) || endpoint.isEmpty()) {
        return false;
    }
    bool removed = false;
    std::vector<String> paths;
    if (!listRegularPaths(QUEUE_DIR, paths, flashLease)) {
        return false;
    }
    for (const String &path : paths) {
        if (isQueuePath(path)) {
            Item item;
            String payloadJson;
            if (!readItemUnlocked(path, item, flashLease, &payloadJson)) {
                LittleFS.remove(path);
                removed = true;
            } else if (item.endpoint.isEmpty()) {
                JsonDocument payload(&psramAllocator);
                const String queuedInstallId =
                    !deserializeJson(payload, payloadJson) ? payload["install_id"].as<String>() : String();
                if (hasCredentials && queuedInstallId == installId) {
                    item.endpoint = endpoint;
                    writeItemUnlocked(item, payloadJson, flashLease);
                } else {
                    LittleFS.remove(path);
                    removed = true;
                }
            } else if (item.endpoint != endpoint) {
                LittleFS.remove(path);
                removed = true;
            }
        }
        flashLease.checkpoint();
    }
    return removed;
}

bool CommunityUploadQueue::pruneUnlocked(
    StorageCoordinator::FlashLease &flashLease) {
    if (!ensureDirectoryUnlocked(flashLease)) {
        return false;
    }
    std::vector<Item> items;
    size_t totalBytes = 0;
    std::vector<String> paths;
    if (!listRegularPaths(QUEUE_DIR, paths, flashLease)) {
        return false;
    }
    for (const String &path : paths) {
        Item item;
        if (isQueuePath(path) &&
            readItemUnlocked(path, item, flashLease)) {
            items.push_back(item);
            totalBytes += item.bytes;
        } else if (isQueuePath(path)) {
            LittleFS.remove(path);
        }
        flashLease.checkpoint();
    }

    std::sort(items.begin(), items.end(), [](Item const &left, Item const &right) { return left.createdAt < right.createdAt; });
    while (!items.empty() && (items.size() > MAX_QUEUE_ITEMS || totalBytes > MAX_QUEUE_BYTES)) {
        const auto removable =
            std::find_if(items.begin(), items.end(), [](Item const &item) { return item.status == Status::Rejected; });
        if (removable == items.end()) {
            return false;
        }
        const Item item = *removable;
        if (LittleFS.remove(item.path)) {
            totalBytes = totalBytes > item.bytes ? totalBytes - item.bytes : 0;
        } else {
            return false;
        }
        items.erase(removable);
        flashLease.checkpoint();
    }
    return items.size() <= MAX_QUEUE_ITEMS && totalBytes <= MAX_QUEUE_BYTES;
}

void CommunityUploadQueue::prune() {
    QueueLock lock(mutex);
    if (lock.locked) {
        auto flashLease = StorageCoordinator::instance().acquireFlash();
        pruneUnlocked(flashLease);
    }
}

#endif // defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL) && !defined(GAGGIMATE_SIM)
