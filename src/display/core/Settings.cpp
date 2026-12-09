#include "Settings.h"
#include "MachineProfiles.h"

#include <algorithm>
#include <cmath>
#include <display/core/AutoTuning.h>
#include <display/core/StorageCoordinator.h>
#include <display/util/ColorConversion.h>
#include <memory>
#include <nvs.h>
#include <utility>

#ifndef ESPRESSORL_SUPABASE_BASE_URL
#define ESPRESSORL_SUPABASE_BASE_URL ""
#endif

static String normalizeRLOptimizerMode(String optimizerMode) {
    optimizerMode.trim();
    return "cpbo";
}

static String normalizeRLCPBOProfileName(String profileName) {
    profileName.trim();
    return profileName == "paper_fidelity" ? "paper_fidelity" : "application";
}

static String normalizeRLCPBOComparisonMode(String comparisonMode) {
    comparisonMode.trim();
    return comparisonMode == "global_previous" ? "global_previous" : "best_incumbent";
}

std::vector<AutoWakeupSchedule>
PreferencesCodec<std::vector<AutoWakeupSchedule>>::read(Preferences &prefs, const char *key,
                                                        const std::vector<AutoWakeupSchedule> &def) {
    String schedulesStr = prefs.getString(key, "");
    std::vector<AutoWakeupSchedule> schedules;

    if (schedulesStr.length() > 0) {
        int start = 0;
        int end = schedulesStr.indexOf(';');

        while (end != -1 || start < schedulesStr.length()) {
            String scheduleStr = (end != -1) ? schedulesStr.substring(start, end) : schedulesStr.substring(start);

            int pipePos = scheduleStr.indexOf('|');
            if (pipePos != -1) {
                String timeStr = scheduleStr.substring(0, pipePos);
                String daysStr = scheduleStr.substring(pipePos + 1);

                AutoWakeupSchedule schedule;
                schedule.time = timeStr;

                if (daysStr.length() == 7) {
                    for (int i = 0; i < 7; i++) {
                        schedule.days[i] = (daysStr.charAt(i) == '1');
                    }
                }

                schedules.push_back(schedule);
            }

            if (end == -1)
                break;
            start = end + 1;
            end = schedulesStr.indexOf(';', start);
        }
    }

    return schedules.empty() ? def : schedules;
}

bool PreferencesCodec<std::vector<AutoWakeupSchedule>>::write(Preferences &prefs, const char *key,
                                                              const std::vector<AutoWakeupSchedule> &value) {
    String serialized = "";
    for (size_t i = 0; i < value.size(); i++) {
        if (i > 0)
            serialized += ";";
        serialized += value[i].time + "|";
        for (int j = 0; j < 7; j++) {
            serialized += value[i].days[j] ? "1" : "0";
        }
    }
    const size_t written = prefs.putString(key, serialized);
    return written > 0 || (serialized.isEmpty() && prefs.getString(key, "__write_failed__").isEmpty());
}

std::atomic<esp_err_t> MachineProfileSelectionCodec::lastError{ESP_OK};

String MachineProfileSelectionCodec::read(Preferences &prefs, const char *key, const String &def) {
    if (prefs.getType(key) != PT_BLOB)
        return prefs.getString(key, def); // Existing firmware stored a string.
    const size_t size = prefs.getBytesLength(key);
    if (size == 0 || size > 3501)
        return def;
    std::unique_ptr<char[]> bytes(new (std::nothrow) char[size]);
    if (!bytes || prefs.getBytes(key, bytes.get(), size) != size || bytes[size - 1] != '\0')
        return def;
    return String(bytes.get());
}

bool MachineProfileSelectionCodec::write(Preferences &, const char *key, const String &value) {
    // Use the NVS API here to retain the precise error; Preferences only returns a byte count.
    nvs_handle_t handle;
    esp_err_t error = nvs_open(PREFERENCES_KEY, NVS_READWRITE, &handle);
    if (error == ESP_OK) {
        error = nvs_set_blob(handle, key, value.c_str(), value.length() + 1);
        if (error == ESP_OK)
            error = nvs_commit(handle);
        nvs_close(handle);
    }
    lastError = error;
    return error == ESP_OK;
}

String Settings::getSaveError() const {
    const esp_err_t error = MachineProfileSelectionCodec::lastError.load();
    return error == ESP_OK ? String("Settings storage readback failed")
                           : String("Machine profile storage: ") + esp_err_to_name(error);
}

bool Settings::setMachineProfileSelection(const String &value) {
    String reference;
    if (!machineProfileReference(value, reference))
        return false;
    machineProfileSelection.set(reference);
    return true;
}

Settings::Settings() {
    auto flashLease = StorageCoordinator::instance().acquireFlash();
    preferences.begin(PREFERENCES_KEY, true);
    for (auto *property : registry) {
        property->load(preferences);
    }
    // Copy the saved brew gains once when upgrading to separate steam tuning.
    if (steamPid.get().isEmpty()) {
        const String brewPid = pid.get();
        const int firstSeparator = brewPid.indexOf(',');
        const int secondSeparator = brewPid.indexOf(',', firstSeparator + 1);
        const int feedforwardSeparator = brewPid.indexOf(',', secondSeparator + 1);
        steamPid.set(feedforwardSeparator >= 0 ? brewPid.substring(0, feedforwardSeparator) : brewPid);
    }
    // Migrate an older full snapshot without reapplying any machine values.
    if (!setMachineProfileSelection(machineProfileSelection.get()))
        ESP_LOGW("MachineProfile", "Could not convert saved profile reference; keeping the existing selection");

    // Persist the initial copy, so later Cup scale edits remain independent.
    if (!preferences.isKey("sd_pf_scale")) {
        portafilterScale.initDefault("");
        portafilterScale.set(smartDoseScale.get());
    }

    if (preferences.isKey("pss") && preferences.getType("pss") == PT_U8) {
        preferredScaleSource.initDefault("");
        preferredScaleSource.set("auto");
        if (!preferences.isKey("sst"))
            persistentSteamState.set(preferences.getBool("pss", false));
    }
    if (!preferences.isKey("steam_mode")) {
        const bool independent = preferences.getBool("steam_ind", false);
        const bool remember = preferences.getBool("rss", false);
        defaultSteamMode.set(independent ? (remember ? 2 : 0) : 1);
        defaultSteamMode.persist();
    }
    // Legacy migrations: derive defaults for keys that were never persisted
    // Derive defaults for keys that were never persisted.
    if (!preferences.isKey("rl_up_base")) {
        rlUploadBaseUrl.initDefault(ESPRESSORL_SUPABASE_BASE_URL);
    }
    if (!preferences.isKey("rl_provider")) {
        rlAutoTuningProviderMode.initDefault(rlAutoTuningEnabled.get() ? AutoTuning::PROVIDER_OFF_BOARD
                                                                       : AutoTuning::PROVIDER_DISABLED);
    } else {
        const std::string providerMode = AutoTuning::normalizeProviderMode(rlAutoTuningProviderMode.get().c_str());
        rlAutoTuningProviderMode.initDefault(providerMode.c_str());
    }
    rlOptimizerMode.initDefault(normalizeRLOptimizerMode(rlOptimizerMode.get()));
    rlCPBOProfileName.initDefault(normalizeRLCPBOProfileName(rlCPBOProfileName.get()));
    rlCPBOComparisonMode.initDefault(normalizeRLCPBOComparisonMode(rlCPBOComparisonMode.get()));
    std::string recipeDomainError;
    if (!AutoTuning::validateRecipeDomain(getRLRecipeDomain(), recipeDomainError)) {
        const AutoTuning::RecipeDomain defaults;
        rlGrindRadiusSteps.initDefault(defaults.grindRadiusSteps);
        rlDoseMinG.initDefault(defaults.doseMinG);
        rlDoseMaxG.initDefault(defaults.doseMaxG);
        rlTargetOutputMinG.initDefault(defaults.targetOutputMinG);
        rlTargetOutputMaxG.initDefault(defaults.targetOutputMaxG);
    }
    if (!preferences.isKey("ssc_br")) {
        savedBrewScale.initDefault(savedScale.get());
    }
    if (!preferences.isKey("ssc_gr")) {
        savedGrindScale.initDefault(savedScale.get());
    }
    if (!preferences.isKey("sg_m")) {
        smartGrindMode.initDefault(smartGrindToggle.get() ? 1 : 0);
    }
    sunriseR = preferences.getInt("sr_r", 0);
    sunriseG = preferences.getInt("sr_g", 250);
    sunriseB = preferences.getInt("sr_b", 150);
    sunriseW = preferences.getInt("sr_w", 255);
    if (!preferences.isKey("sr_i")) {
        sunriseIdle.initDefault(ColorConversion::toHex(sunriseR, sunriseG, sunriseB, sunriseW));
    }
    // Installs from before the setup wizard already generated an AP password; don't send them through it
    const bool setupKnown = preferences.isKey("setup_ok");
    const bool legacyInstall = !setupKnown && preferences.isKey("wap");
    preferences.end();
    logMachineProfile("Loaded", machineProfileSelection.get());
    if (legacyInstall) {
        setupDone.set(true);
    } else if (!setupKnown) {
        setupDone.persist(); // record "not done" now, or the AP password saved this boot reads as a legacy install next boot
    }

    xTaskCreate(loopTask, "Settings::loop", configMINIMAL_STACK_SIZE * 6, this, 1, &taskHandle);
}

void Settings::batchUpdate(const SettingsCallback &callback) {
    // Changed properties mark themselves dirty; the next flush writes them in one NVS session
    callback(this);
}

bool Settings::save(bool noDelay) { return !noDelay || doSave(); }

void Settings::setTargetSteamTemp(const int target_steam_temp) { targetSteamTemp.set(target_steam_temp); }

void Settings::setTargetWaterTemp(const int target_water_temp) { targetWaterTemp.set(target_water_temp); }

void Settings::setTemperatureOffset(const int temperature_offset) { temperatureOffset.set(temperature_offset); }

void Settings::setPressureOffset(const float pressure_offset) { pressureOffset.set(pressure_offset); }

void Settings::setPressureScaling(const float pressure_scaling) { pressureScaling.set(pressure_scaling); }

void Settings::setScaleFactors(float scale_factor_1, float scale_factor_2) {
    scaleFactor1.set(scale_factor_1);
    scaleFactor2.set(scale_factor_2);
}

void Settings::setHardwareScaleConfiguration(uint16_t sample_rate_sps, float idle_alpha, float active_alpha) {
    hardwareScaleSampleRateSps.set((sample_rate_sps == 10 || sample_rate_sps == 80) ? sample_rate_sps
                                                                                    : DEFAULT_HARDWARE_SCALE_SAMPLE_RATE_SPS);
    hardwareScaleIdleAlpha.set(
        std::isfinite(idle_alpha) && idle_alpha > 0.0f && idle_alpha <= 1.0f ? idle_alpha : DEFAULT_HARDWARE_SCALE_IDLE_ALPHA);
    hardwareScaleActiveAlpha.set(std::isfinite(active_alpha) && active_alpha > 0.0f && active_alpha <= 1.0f
                                     ? active_alpha
                                     : DEFAULT_HARDWARE_SCALE_ACTIVE_ALPHA);
}

void Settings::setPreferredScaleSource(const String &scaleSource) {
    if (scaleSource == "hardware" || scaleSource == "bluetooth" || scaleSource == "auto") {
        preferredScaleSource.set(scaleSource);
    }
}

void Settings::setTargetGrindVolume(double target_grind_volume) { targetGrindVolume.set(target_grind_volume); }

void Settings::setTargetGrindDuration(const int target_duration) { targetGrindDuration.set(target_duration); }

void Settings::setBrewDelay(double brew_Delay) { brewDelay.set(std::clamp(brew_Delay, 0.0, 4000.0)); }

void Settings::setHardwareBrewDelay(double hardware_brew_delay) {
    hardwareBrewDelay.set(std::clamp(hardware_brew_delay, 0.0, 4000.0));
}

void Settings::setGrindDelay(double grind_Delay) { grindDelay.set(std::clamp(grind_Delay, 0.0, 4000.0)); }

void Settings::setDelayAdjust(bool delay_adjust) { delayAdjust.set(delay_adjust); }

void Settings::setStartupMode(const int startup_mode) { startupMode.set(startup_mode); }

void Settings::setStandbyTimeout(int standby_timeout) { standbyTimeout.set(standby_timeout); }

void Settings::setPid(const String &pid) { this->pid.set(pid); }

void Settings::setSteamPid(const String &pid) { steamPid.set(pid); }

void Settings::setHeaterCoordinationEnabled(bool enabled) { heaterCoordinationEnabled.set(enabled); }

void Settings::setHeaterHandoverMs(int handoverMs) {
    heaterHandoverMs.set(std::clamp(handoverMs, MIN_HEATER_HANDOVER_MS, MAX_HEATER_HANDOVER_MS));
}

void Settings::setPumpModelCoeffs(const String &pumpModelCoeffs) { this->pumpModelCoeffs.set(pumpModelCoeffs); }

void Settings::setPumpSlipCoeffs(const String &pumpSlipCoeffs) { this->pumpSlipCoeffs.set(pumpSlipCoeffs); }

void Settings::setWifiSsid(const String &wifiSsid) { this->wifiSsid.set(wifiSsid); }

void Settings::setWifiPassword(const String &wifiPassword) { this->wifiPassword.set(wifiPassword); }

void Settings::setWifiApPassword(const String &wifiApPassword) { this->wifiApPassword.set(wifiApPassword); }

void Settings::setMdnsName(const String &mdnsName) { this->mdnsName.set(mdnsName); }

void Settings::setHomekit(const bool homekit) { this->homekit.set(homekit); }

void Settings::setVolumetricTarget(bool volumetric_target) { volumetricTarget.set(volumetric_target); }

void Settings::setOTAChannel(const String &otaChannel) { this->otaChannel.set(otaChannel); }

void Settings::setSavedScale(const String &savedScale) {
    this->savedScale.set(savedScale);
    savedBrewScale.set(savedScale);
    savedGrindScale.set(savedScale);
}

void Settings::setSavedBrewScale(const String &savedScale) { this->savedBrewScale.set(savedScale); }

void Settings::setSavedGrindScale(const String &savedScale) { this->savedGrindScale.set(savedScale); }

void Settings::setSavedScaleName(const String &savedScaleName) { this->savedScaleName.set(savedScaleName); }

void Settings::setBoilerFillActive(bool boiler_fill_active) { boilerFillActive.set(boiler_fill_active); }

void Settings::setStartupFillTime(int startup_fill_time) { startupFillTime.set(startup_fill_time); }

void Settings::setSteamFillTime(int steam_fill_time) { steamFillTime.set(steam_fill_time); }

void Settings::setSmartGrindActive(bool smart_grind_active) { smartGrindActive.set(smart_grind_active); }

void Settings::setSetupDone(bool setup_done) { setupDone.set(setup_done); }

void Settings::setMahlkonigActive(bool mahlkonig_active) { mahlkonigActive.set(mahlkonig_active); }

void Settings::setMahlkonigRecipeProfiles(String profiles) { mahlkonigRecipeProfiles.set(profiles); }

void Settings::setSmartGrindIp(String smart_grind_ip) { smartGrindIp.set(smart_grind_ip); }

void Settings::setSmartGrindMode(int smart_grind_mode) { smartGrindMode.set(smart_grind_mode); }

void Settings::setHomeAssistant(const bool homeAssistant) { this->homeAssistant.set(homeAssistant); }

void Settings::setHomeAssistantIP(const String &homeAssistantIP) { this->homeAssistantIP.set(homeAssistantIP); }

void Settings::setHomeAssistantPort(const int homeAssistantPort) { this->homeAssistantPort.set(homeAssistantPort); }

void Settings::setHomeAssistantTopic(const String &homeAssistantTopic) { this->homeAssistantTopic.set(homeAssistantTopic); }

void Settings::setHomeAssistantUser(const String &homeAssistantUser) { this->homeAssistantUser.set(homeAssistantUser); }

void Settings::setHomeAssistantPassword(const String &homeAssistantPassword) {
    this->homeAssistantPassword.set(homeAssistantPassword);
}

void Settings::setMomentaryButtons(bool momentary_buttons) { momentaryButtons.set(momentary_buttons); }

void Settings::setFlushDuration(int seconds) { flushDuration.set(std::clamp(seconds, 0, MAX_FLUSH_DURATION_S)); }

// Clamp to the WarningLevel range so a bad web value can't leave a warning in an undefined state.
static int clampWarningLevel(int level) {
    return level < WARNING_LEVEL_IGNORE ? WARNING_LEVEL_IGNORE : (level > WARNING_LEVEL_ERROR ? WARNING_LEVEL_ERROR : level);
}

void Settings::setWarnWaterLevel(int level) { warnWaterLevel.set(clampWarningLevel(level)); }

void Settings::setWarnFlush(int level) { warnFlush.set(clampWarningLevel(level)); }

void Settings::setWarnSteamSwitch(int level) { warnSteamSwitch.set(clampWarningLevel(level)); }

void Settings::setWarnScaleConnected(int level) { warnScaleConnected.set(clampWarningLevel(level)); }

void Settings::setWarnScaleBattery(int level) { warnScaleBattery.set(clampWarningLevel(level)); }

void Settings::setWarnTemperature(int level) { warnTemperature.set(clampWarningLevel(level)); }

void Settings::setWarnBackflush(int level) { warnBackflush.set(clampWarningLevel(level)); }

void Settings::setWarnDescaling(int level) { warnDescaling.set(clampWarningLevel(level)); }

void Settings::setBackflushIntervalDays(int days) { backflushIntervalDays.set(std::max(0, days)); }

void Settings::setBackflushIntervalShots(int shots) { backflushIntervalShots.set(std::max(0, shots)); }

void Settings::setDescalingIntervalWeeks(int weeks) { descalingIntervalWeeks.set(std::max(0, weeks)); }

void Settings::setDescalingIntervalShots(int shots) { descalingIntervalShots.set(std::max(0, shots)); }

void Settings::setLastBackflushTime(unsigned long time) { lastBackflushTime.set(time); }

void Settings::setLastDescalingTime(unsigned long time) { lastDescalingTime.set(time); }

void Settings::setShotsSinceBackflush(int shots) { shotsSinceBackflush.set(std::max(0, shots)); }

void Settings::setShotsSinceDescaling(int shots) { shotsSinceDescaling.set(std::max(0, shots)); }

void Settings::setTimezone(String timezone) { this->timezone.set(timezone); }

void Settings::setClockFormat(bool clock_24h_format) { clock24hFormat.set(clock_24h_format); }

void Settings::setSelectedProfile(String selected_profile) { selectedProfile.set(selected_profile); }

void Settings::setStartupProfile(String startup_profile) { startupProfile.set(startup_profile); }

void Settings::setFavoritedProfiles(const std::vector<String> &favorited_profiles) { favoritedProfiles.set(favorited_profiles); }

void Settings::addFavoritedProfile(String profile) {
    std::vector<String> profiles = favoritedProfiles.get();
    if (std::find(profiles.begin(), profiles.end(), profile) != profiles.end()) {
        return;
    }
    profiles.emplace_back(std::move(profile));
    favoritedProfiles.set(profiles);
}

void Settings::removeFavoritedProfile(String profile) {
    std::vector<String> profiles = favoritedProfiles.get();
    profiles.erase(std::remove(profiles.begin(), profiles.end(), profile), profiles.end());
    favoritedProfiles.set(profiles);
}

void Settings::setProfileOrder(std::vector<String> profile_order) {
    std::vector<String> cleaned;
    cleaned.reserve(profile_order.size());
    for (auto &id : profile_order) {
        if (id.isEmpty())
            continue;
        if (std::find(cleaned.begin(), cleaned.end(), id) == cleaned.end()) {
            cleaned.emplace_back(std::move(id));
        }
    }

    profileOrder.set(cleaned);
}

void Settings::setMainBrightness(int main_brightness) { mainBrightness.set(main_brightness); }

void Settings::setStandbyBrightness(int standby_brightness) { standbyBrightness.set(standby_brightness); }

void Settings::setStandbyBrightnessTimeout(int standby_brightness_timeout) {
    standbyBrightnessTimeout.set(standby_brightness_timeout);
}

void Settings::setWifiApTimeout(int timeout) { wifiApTimeout.set(timeout); }

void Settings::setSteamPumpPercentage(float steam_pump_percentage) { steamPumpPercentage.set(steam_pump_percentage); }

void Settings::setSteamPumpCutoff(float steam_pump_cutoff) { steamPumpCutoff.set(steam_pump_cutoff); }

void Settings::setThemeMode(int theme_mode) { themeMode.set(theme_mode); }

void Settings::setStatusDisplayMode(int status_display_mode) { statusDisplayMode.set(status_display_mode); }

void Settings::setHistoryIndex(int history_index) { historyIndex.set(history_index); }

bool Settings::saveHistoryClearedBefore(int nextHistoryId) {
    historyClearedBefore.set(std::max(historyClearedBefore.get(), nextHistoryId));
    return save(true) && !historyClearedBefore.isDirty();
}

void Settings::setSunriseR(int sunrise_r) { sunriseR = sunrise_r; }

void Settings::setSunriseG(int sunrise_g) { sunriseG = sunrise_g; }

void Settings::setSunriseB(int sunrise_b) { sunriseB = sunrise_b; }

void Settings::setSunriseW(int sunrise_w) { sunriseW = sunrise_w; }

void Settings::setSunriseIdle(String hexColor) { sunriseIdle.set(hexColor); }

void Settings::setSunriseActive(String hexColor) { sunriseActive.set(hexColor); }

void Settings::setSunriseFinished(String hexColor) { sunriseFinished.set(hexColor); }

void Settings::setSunriseError(String hexColor) { sunriseError.set(hexColor); }

void Settings::setSunriseExtBrightness(int sunrise_ext_brightness) { sunriseExtBrightness.set(sunrise_ext_brightness); }

void Settings::setEmptyTankDistance(int empty_tank_distance) { emptyTankDistance.set(empty_tank_distance); }

void Settings::setFullTankDistance(int full_tank_distance) { fullTankDistance.set(full_tank_distance); }

void Settings::setAltRelayFunction(int alt_relay_function) { altRelayFunction.set(alt_relay_function); }

void Settings::setAutoWakeupEnabled(bool enabled) { autowakeupEnabled.set(enabled); }

void Settings::setAutoWakeupSchedules(const std::vector<AutoWakeupSchedule> &schedules) { autowakeupSchedules.set(schedules); }

void Settings::setButtonBehavior(int index, String behavior) {
    std::vector<String> behaviors = buttonBehavior.get();
    if (index < 0 || index >= behaviors.size()) {
        return;
    }
    behaviors[index] = std::move(behavior);
    buttonBehavior.set(behaviors);
}

void Settings::setButtonBehaviorList(const std::vector<String> &behavior_list) { buttonBehavior.set(behavior_list); }

void Settings::setRLAutoTuningEnabled(const bool enabled) { rlAutoTuningEnabled.set(enabled); }

void Settings::setRLLocalOptimizationEnabled(const bool enabled) { rlLocalOptimizationEnabled.set(enabled); }

void Settings::setRLOptimizationPaused(const bool paused) { rlOptimizationPaused.set(paused); }

void Settings::setRLCommunityUploadEnabled(const bool enabled) { rlCommunityUploadEnabled.set(enabled); }

void Settings::setRLCommunityUploadPrompted(const bool prompted) { rlCommunityUploadPrompted.set(prompted); }

void Settings::setRLUploadBaseUrl(const String &url) {
    String normalized = url;
    normalized.trim();
    if (normalized != rlUploadBaseUrl.get()) {
        rlUploadInstallId.set("");
        rlUploadTokenId.set("");
        rlUploadSecret.set("");
#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL)
        rlUploadEd25519Seed.set("");
        rlUploadEd25519Pub.set("");
        rlPriorEtag.set("");
#endif
    }
    rlUploadBaseUrl.set(normalized);
}

void Settings::setRLUploadCredentials(const String &installId, const String &tokenId, const String &secret) {
    String normalizedInstallId = installId;
    String normalizedTokenId = tokenId;
    String normalizedSecret = secret;
    normalizedInstallId.trim();
    normalizedTokenId.trim();
    normalizedSecret.trim();
    rlUploadInstallId.set(normalizedInstallId);
    rlUploadTokenId.set(normalizedTokenId);
    rlUploadSecret.set(normalizedSecret);
}

void Settings::clearRLUploadCredentials() {
    rlUploadInstallId.set("");
    rlUploadTokenId.set("");
    rlUploadSecret.set("");
#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL)
    rlUploadEd25519Seed.set("");
    rlUploadEd25519Pub.set("");
#endif
}

void Settings::setRLAutoTuningProviderMode(const String &providerMode) {
    const std::string normalized = AutoTuning::normalizeProviderMode(providerMode.c_str());
    rlAutoTuningProviderMode.set(normalized.c_str());
}

#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL)
void Settings::setRLOnBoardShadowOnly(const bool shadowOnly) { rlOnBoardShadowOnly.set(shadowOnly); }

void Settings::setRLOnBoardShadowLogging(const bool enabled) { rlOnBoardShadowLogging.set(enabled); }

void Settings::setRLOnBoardTasteLearning(const bool enabled) { rlOnBoardTasteLearning.set(enabled); }

String Settings::getEffectiveRLUploadBaseUrl() const {
    String url = rlUploadBaseUrl.get();
    url.trim();
#if defined(ESPRESSORL_SUPABASE_BASE_URL)
    if (url.isEmpty()) {
        url = ESPRESSORL_SUPABASE_BASE_URL;
        url.trim();
    }
#endif
    while (url.endsWith("/")) {
        url.remove(url.length() - 1);
    }
    return url;
}

void Settings::setRLOnBoardUploadCredentials(const String &installId, const String &tokenId, const String &ed25519SeedHex,
                                             const String &ed25519PubHex) {
    String normalizedInstallId = installId;
    String normalizedTokenId = tokenId;
    String normalizedSeed = ed25519SeedHex;
    String normalizedPub = ed25519PubHex;
    normalizedInstallId.trim();
    normalizedTokenId.trim();
    normalizedSeed.trim();
    normalizedSeed.toLowerCase();
    normalizedPub.trim();
    normalizedPub.toLowerCase();
    rlUploadInstallId.set(normalizedInstallId);
    rlUploadTokenId.set(normalizedTokenId);
    rlUploadSecret.set("");
    rlUploadEd25519Seed.set(normalizedSeed);
    rlUploadEd25519Pub.set(normalizedPub);
}

void Settings::setRLPriorUrl(const String &url) {
    String normalized = url;
    normalized.trim();
    if (normalized != rlPriorUrl.get()) {
        rlPriorEtag.set("");
    }
    rlPriorUrl.set(normalized);
}

String Settings::getEffectiveRLPriorUrl() const {
    String url = rlPriorUrl.get();
    url.trim();
    if (!url.isEmpty()) {
        return url;
    }
#if defined(ESPRESSORL_PRIOR_URL)
    url = ESPRESSORL_PRIOR_URL;
    url.trim();
    if (!url.isEmpty()) {
        return url;
    }
#endif
    const String base = getEffectiveRLUploadBaseUrl();
    if (base.isEmpty()) {
        return "";
    }
    return base + "/storage/v1/object/public/espressorl-priors/prior.bin";
}

void Settings::setRLPriorEtag(const String &etag) {
    String normalized = etag;
    normalized.trim();
    rlPriorEtag.set(normalized);
}
#endif

void Settings::setRLBeanContextId(const String &contextId) {
#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL)
    // Reset manual Taste Learning whenever switching to a new/different bean so fresh-bag
    // manual grind dial-in shots never inadvertently pollute H_bean.
    if (contextId != rlBeanContextId.get()) {
        rlOnBoardTasteLearning.set(false);
    }
#endif
    rlBeanContextId.set(contextId);
}

void Settings::setRLBeanContextName(const String &contextName) { rlBeanContextName.set(contextName); }

void Settings::setRLBeanContextsJson(const String &contextsJson) { rlBeanContextsJson.set(contextsJson); }

void Settings::setRLGrinderContextId(const String &contextId) { rlGrinderContextId.set(contextId); }

void Settings::setRLGrinderContextName(const String &contextName) { rlGrinderContextName.set(contextName); }

void Settings::setRLGrinderContextsJson(const String &contextsJson) { rlGrinderContextsJson.set(contextsJson); }

void Settings::setRLTasteGoalsJson(const String &tasteGoalsJson) { rlTasteGoalsJson.set(tasteGoalsJson); }

void Settings::setRLOptimizerMode(const String &optimizerMode) { rlOptimizerMode.set(normalizeRLOptimizerMode(optimizerMode)); }

void Settings::setRLCPBOProfileName(const String &profileName) {
    rlCPBOProfileName.set(normalizeRLCPBOProfileName(profileName));
}

void Settings::setRLCPBOComparisonMode(const String &comparisonMode) {
    rlCPBOComparisonMode.set(normalizeRLCPBOComparisonMode(comparisonMode));
}

AutoTuning::OptimizerConfiguration Settings::getRLOptimizerConfiguration() const {
    AutoTuning::OptimizerConfiguration configuration;
    configuration.autoTuningEnabled = isRLAutoTuningEnabled();
    configuration.localOptimizationEnabled = isRLLocalOptimizationEnabled();
    configuration.optimizationPaused = isRLOptimizationPaused();
    configuration.providerMode =
        AutoTuning::providerModeFromKey(getRLAutoTuningProviderMode().c_str()).value_or(AutoTuning::ProviderMode::Disabled);
    configuration.beanContextSelected = !getRLBeanContextId().isEmpty();
#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL)
    configuration.liveAssistEnabled = !isRLOnBoardShadowOnly();
    configuration.tasteLearningEnabled = isRLOnBoardTasteLearning();
#else
    configuration.liveAssistEnabled = false;
    configuration.tasteLearningEnabled = false;
#endif
    return configuration;
}

AutoTuning::RecipeDomain Settings::getRLRecipeDomain() const {
    return {
        rlGrindRadiusSteps.get(), rlDoseMinG.get(), rlDoseMaxG.get(), rlTargetOutputMinG.get(), rlTargetOutputMaxG.get(),
    };
}

bool Settings::setRLRecipeDomain(AutoTuning::RecipeDomain const &domain) {
    std::string reason;
    if (!AutoTuning::validateRecipeDomain(domain, reason)) {
        return false;
    }
    rlGrindRadiusSteps.set(domain.grindRadiusSteps);
    rlDoseMinG.set(domain.doseMinG);
    rlDoseMaxG.set(domain.doseMaxG);
    rlTargetOutputMinG.set(domain.targetOutputMinG);
    rlTargetOutputMaxG.set(domain.targetOutputMaxG);
    return true;
}

int Settings::getScaleSource() const {
#ifdef GAGGIMATE_DISABLE_HARDWARE_SCALE
    if (scaleSource.get() == 2) {
        return 3;
    }
#endif
    return scaleSource.get();
}

void Settings::setScaleSource(int scale_source) {
#ifdef GAGGIMATE_DISABLE_HARDWARE_SCALE
    if (scale_source == 2) {
        scale_source = 3;
    }
#endif
    scaleSource.set(scale_source);
    if (onScaleSourceChange) {
        onScaleSourceChange(scale_source);
    }
}

void Settings::setScaleCalibration1(float calibration1) { scaleCalibration1.set(calibration1); }

void Settings::setScaleCalibration2(float calibration2) { scaleCalibration2.set(calibration2); }

void Settings::setScaleOffset1(long offset1) { scaleOffset1.set(offset1); }

void Settings::setScaleOffset2(long offset2) { scaleOffset2.set(offset2); }

void Settings::setScaleCalTimestamp1(long timestamp) { scaleCalTimestamp1.set(timestamp); }

void Settings::setScaleCalTimestamp2(long timestamp) { scaleCalTimestamp2.set(timestamp); }

void Settings::setScaleCalStddev1(float stddev) { scaleCalStddev1.set(stddev); }

void Settings::setScaleCalStddev2(float stddev) { scaleCalStddev2.set(stddev); }

void Settings::setCommutationGain(float commutation_gain) { commutationGain.set(commutation_gain); }

void Settings::setConvergenceGain(float convergence_gain) { convergenceGain.set(convergence_gain); }

void Settings::setIntegralGain(float integral_gain) { integralGain.set(integral_gain); }

void Settings::setMaxPumpPower(float max_pump_power) { maxPumpPower.set(max_pump_power); }

bool Settings::doSave() {
    // The periodic task and immediate WebUI saves share one Preferences handle.
    std::lock_guard<std::mutex> lock(saveMutex);
    if (std::none_of(registry.begin(), registry.end(), [](const PropertyBase *property) { return property->isDirty(); })) {
        return true;
    }
    auto flashLease = StorageCoordinator::instance().tryAcquireFlash();
    if (!flashLease) {
        return false;
    }
    ESP_LOGI("Settings", "Saving changed settings");
    if (!preferences.begin(PREFERENCES_KEY, false)) {
        ESP_LOGE("Settings", "Could not open settings storage");
        return false;
    }
    const bool profileChanged = machineProfileSelection.isDirty();
    for (auto *property : registry) {
        property->store(preferences);
    }
    const bool profileSaved =
        !profileChanged || (preferences.isKey("mc_profile") &&
                            MachineProfileSelectionCodec::read(preferences, "mc_profile", "") == machineProfileSelection.get());
    if (!profileSaved) {
        // Retry a failed readback even if the write itself succeeded.
        machineProfileSelection.persist();
        ESP_LOGE("Settings", "Could not persist machine profile selection (free NVS entries: %u)",
                 static_cast<unsigned>(preferences.freeEntries()));
    }
    preferences.end();
    if (profileChanged && profileSaved)
        logMachineProfile("Selected", machineProfileSelection.get());
    return profileSaved;
}

[[noreturn]] void Settings::loopTask(void *arg) {
    auto *settings = static_cast<Settings *>(arg);
    while (true) {
        settings->doSave();
        vTaskDelay(5000 / portTICK_PERIOD_MS);
    }
}

void Settings::setPersistentSteamState(bool enabled) {
    persistentSteamState.set(enabled);
    save(true);
}

gm::MachineHardwareSettings Settings::getMachineHardware() const {
    auto value = defaultMachineHardware();
    if (ntcBrewNominalResistance.get() > 0)
        value.ntc_brew_nominal_resistance = ntcBrewNominalResistance.get();
    if (ntcBrewSeriesResistance.get() > 0)
        value.ntc_brew_series_resistance = ntcBrewSeriesResistance.get();
    if (ntcBrewSupplyVoltage.get() > 0)
        value.ntc_brew_supply_voltage = ntcBrewSupplyVoltage.get();
    if (ntcBrewBeta.get() > 0)
        value.ntc_brew_beta = ntcBrewBeta.get();
    if (ntcSteamNominalResistance.get() > 0)
        value.ntc_steam_nominal_resistance = ntcSteamNominalResistance.get();
    if (ntcSteamSeriesResistance.get() > 0)
        value.ntc_steam_series_resistance = ntcSteamSeriesResistance.get();
    if (ntcSteamSupplyVoltage.get() > 0)
        value.ntc_steam_supply_voltage = ntcSteamSupplyVoltage.get();
    if (ntcSteamBeta.get() > 0)
        value.ntc_steam_beta = ntcSteamBeta.get();
    value.tank_level_enabled = tankLevelEnabled.get();
    value.steam_level_enabled = steamLevelEnabled.get();
    value.steam_level_debounce_checks = steamLevelDebounceChecks.get();
    return value;
}
