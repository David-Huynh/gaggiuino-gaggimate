#include "LittleFSUtil.h"

#include <LittleFS.h>
#include <display/core/StorageCoordinator.h>
#ifndef GAGGIMATE_SIM
#include <sys/stat.h>
#endif

namespace LittleFSUtil {

String pathFromEntry(const char *directory, const String &entryName) {
    if (entryName.startsWith("/")) {
        return entryName;
    }

    String normalizedDirectory = directory;
    if (!normalizedDirectory.startsWith("/")) {
        normalizedDirectory = "/" + normalizedDirectory;
    }
    while (normalizedDirectory.length() > 1 && normalizedDirectory.endsWith("/")) {
        normalizedDirectory.remove(normalizedDirectory.length() - 1);
    }

    const String relativeDirectory = normalizedDirectory.substring(1);
    if (entryName == relativeDirectory || entryName.startsWith(relativeDirectory + "/")) {
        return "/" + entryName;
    }
    return normalizedDirectory == "/" ? "/" + entryName : normalizedDirectory + "/" + entryName;
}

bool existsQuietly(const String &path) {
    auto flashLease = StorageCoordinator::instance().acquireFlash();
#ifdef GAGGIMATE_SIM
    return LittleFS.exists(path);
#else
    const String vfsPath = path.startsWith("/littlefs/") || path == "/littlefs"
                               ? path
                               : (path.startsWith("/") ? "/littlefs" + path : "/littlefs/" + path);
    struct stat info {};
    return ::stat(vfsPath.c_str(), &info) == 0;
#endif
}

bool fileSizeQuietly(const String &path, size_t &sizeOut) {
    sizeOut = 0;
    auto flashLease = StorageCoordinator::instance().acquireFlash();
#ifdef GAGGIMATE_SIM
    File file = LittleFS.open(path, FILE_READ);
    if (!file || file.isDirectory()) {
        if (file) {
            file.close();
        }
        return false;
    }
    sizeOut = file.size();
    file.close();
    return true;
#else
    const String vfsPath = path.startsWith("/littlefs/") || path == "/littlefs"
                               ? path
                               : (path.startsWith("/") ? "/littlefs" + path : "/littlefs/" + path);
    struct stat info {};
    if (::stat(vfsPath.c_str(), &info) != 0 || S_ISDIR(info.st_mode)) {
        return false;
    }
    sizeOut = info.st_size > 0 ? static_cast<size_t>(info.st_size) : 0;
    return true;
#endif
}

bool removeIfExists(const String &path) {
    auto flashLease = StorageCoordinator::instance().acquireFlash();
    return !existsQuietly(path) || LittleFS.remove(path);
}

} // namespace LittleFSUtil
