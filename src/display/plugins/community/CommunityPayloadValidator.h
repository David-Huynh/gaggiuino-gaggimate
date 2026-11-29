#ifndef COMMUNITYPAYLOADVALIDATOR_H
#define COMMUNITYPAYLOADVALIDATOR_H

#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL) && !defined(GAGGIMATE_SIM)

#include <Arduino.h>
#include <ArduinoJson.h>
#include <cstddef>

namespace CommunityPayloadValidator {

inline constexpr size_t MAX_PAYLOAD_BYTES = 128 * 1024;

bool validateRecord(JsonObjectConst payload, const String &recordType, const String &recordId, String &reason);
bool serializeValidated(JsonObjectConst payload, const String &recordType, const String &recordId, String &payloadJson,
                        String &reason);

} // namespace CommunityPayloadValidator

#endif // defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL) && !defined(GAGGIMATE_SIM)
#endif // COMMUNITYPAYLOADVALIDATOR_H
