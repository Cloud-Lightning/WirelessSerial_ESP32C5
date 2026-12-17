#include "AppStorage.hpp"

#include <algorithm>
#include <cctype>
#include <cstring>
#include <dirent.h>
#include <cstdio>
#include <iterator>
#include <sys/stat.h>

extern "C" {
#include "esp_err.h"
#include "esp_log.h"
#include "esp_spiffs.h"
}

namespace wireless_serial {

namespace {

constexpr const char *kTagStorage = "wireless-storage";
bool g_storageReady = false;

bool fileExists(const char *path)
{
    if (path == nullptr) {
        return false;
    }
    struct stat st {};
    return (::stat(path, &st) == 0) && ((st.st_mode & S_IFREG) != 0);
}

bool fileSize(const char *path, std::size_t &bytes)
{
    bytes = 0U;
    if (path == nullptr) {
        return false;
    }
    struct stat st {};
    if ((::stat(path, &st) != 0) || ((st.st_mode & S_IFREG) == 0)) {
        return false;
    }
    bytes = static_cast<std::size_t>(st.st_size);
    return true;
}

bool removeFileIfExists(const char *path)
{
    if (path == nullptr) {
        return false;
    }
    if (!fileExists(path)) {
        return true;
    }
    return std::remove(path) == 0;
}

bool equalsIgnoreCase(const char *a, const char *b)
{
    if (a == nullptr || b == nullptr) {
        return false;
    }
    while (*a != '\0' && *b != '\0') {
        if (std::tolower(static_cast<unsigned char>(*a)) != std::tolower(static_cast<unsigned char>(*b))) {
            return false;
        }
        ++a;
        ++b;
    }
    return *a == '\0' && *b == '\0';
}

const char *extensionForKind(MediaFileKind kind)
{
    return kind == MediaFileKind::Gif ? ".gif" : ".bmp";
}

const char *supportedExtensionFromName(const char *name, MediaFileKind kind)
{
    const char *ext = std::strrchr(name != nullptr ? name : "", '.');
    if (kind == MediaFileKind::Gif && ext != nullptr && equalsIgnoreCase(ext, ".wsa")) {
        return ".wsa";
    }
    return extensionForKind(kind);
}

const char *baseNameOnly(const char *name)
{
    if (name == nullptr) {
        return "";
    }
    const char *lastSlash = std::strrchr(name, '/');
    const char *lastBackslash = std::strrchr(name, '\\');
    const char *base = name;
    if (lastSlash != nullptr && lastSlash + 1 > base) {
        base = lastSlash + 1;
    }
    if (lastBackslash != nullptr && lastBackslash + 1 > base) {
        base = lastBackslash + 1;
    }
    return base;
}

void sanitizeBaseName(const char *requestedName, char *base, std::size_t baseSize)
{
    if (base == nullptr || baseSize == 0U) {
        return;
    }
    base[0] = '\0';
    const char *src = baseNameOnly(requestedName);
    const char *dot = std::strrchr(src, '.');
    std::size_t used = 0U;
    for (const char *p = src; *p != '\0' && p != dot && used + 1U < baseSize; ++p) {
        const unsigned char ch = static_cast<unsigned char>(*p);
        if (std::isalnum(ch) || ch == '_' || ch == '-') {
            base[used++] = static_cast<char>(ch);
        } else if ((ch == ' ' || ch == '.') && used > 0U && base[used - 1U] != '_') {
            base[used++] = '_';
        }
    }
    while (used > 0U && base[used - 1U] == '_') {
        --used;
    }
    if (used == 0U) {
        std::snprintf(base, baseSize, "media");
        return;
    }
    base[used] = '\0';
}

bool hasTmpSuffix(const char *name)
{
    if (name == nullptr) {
        return false;
    }
    const std::size_t len = std::strlen(name);
    return len >= 4U && std::strcmp(name + len - 4U, ".tmp") == 0;
}

} // namespace

bool initAssetStorage()
{
    if (g_storageReady) {
        return true;
    }

    const esp_vfs_spiffs_conf_t conf = {
        .base_path = kStorageBasePath,
        .partition_label = "storage",
        .max_files = 6,
        .format_if_mount_failed = false,
    };

    const esp_err_t err = esp_vfs_spiffs_register(&conf);
    if ((err != ESP_OK) && (err != ESP_ERR_INVALID_STATE)) {
        ESP_LOGE(kTagStorage, "spiffs mount failed err=%d", static_cast<int>(err));
        return false;
    }

    ESP_LOGI(kTagStorage, "spiffs mounted");
    g_storageReady = true;
    return true;
}

bool assetStorageReady()
{
    return g_storageReady;
}

bool mediaGifExists()
{
    return fileExists(kMediaGifPath);
}

bool mediaBmpExists()
{
    return fileExists(kMediaBmpPath);
}

bool mediaGifSize(std::size_t &bytes)
{
    return fileSize(kMediaGifPath, bytes);
}

bool mediaBmpSize(std::size_t &bytes)
{
    return fileSize(kMediaBmpPath, bytes);
}

bool deleteMediaGif()
{
    return removeFileIfExists(kMediaGifPath);
}

bool deleteMediaBmp()
{
    return removeFileIfExists(kMediaBmpPath);
}

bool mediaStorageInfo(std::size_t &totalBytes, std::size_t &usedBytes)
{
    totalBytes = 0U;
    usedBytes = 0U;
    if (!g_storageReady) {
        return false;
    }
    size_t total = 0;
    size_t used = 0;
    if (esp_spiffs_info("storage", &total, &used) != ESP_OK) {
        return false;
    }
    totalBytes = total;
    usedBytes = used;
    return true;
}

bool mediaFileNameIsSupported(const char *name, MediaFileKind *kind)
{
    const char *base = baseNameOnly(name);
    if (base[0] == '\0' || std::strchr(base, '/') != nullptr || std::strchr(base, '\\') != nullptr || hasTmpSuffix(base)) {
        return false;
    }
    const char *ext = std::strrchr(base, '.');
    if (ext == nullptr) {
        return false;
    }
    if (equalsIgnoreCase(ext, ".gif") || equalsIgnoreCase(ext, ".wsa")) {
        if (kind != nullptr) {
            *kind = MediaFileKind::Gif;
        }
        return true;
    }
    if (equalsIgnoreCase(ext, ".bmp")) {
        if (kind != nullptr) {
            *kind = MediaFileKind::Bmp;
        }
        return true;
    }
    return false;
}

bool mediaFilePath(const char *name, char *path, std::size_t pathSize)
{
    if (path == nullptr || pathSize == 0U || !mediaFileNameIsSupported(name)) {
        return false;
    }
    const int written = std::snprintf(path, pathSize, "%s/%s", kStorageBasePath, baseNameOnly(name));
    return written > 0 && static_cast<std::size_t>(written) < pathSize;
}

bool mediaLvglPath(const char *name, char *path, std::size_t pathSize)
{
    if (path == nullptr || pathSize == 0U || !mediaFileNameIsSupported(name)) {
        return false;
    }
    const int written = std::snprintf(path, pathSize, "S:/%s", baseNameOnly(name));
    return written > 0 && static_cast<std::size_t>(written) < pathSize;
}

bool mediaFileExists(const char *name)
{
    char path[160]{};
    return mediaFilePath(name, path, sizeof(path)) && fileExists(path);
}

bool mediaFileSize(const char *name, std::size_t &bytes)
{
    char path[160]{};
    return mediaFilePath(name, path, sizeof(path)) && fileSize(path, bytes);
}

bool deleteMediaFile(const char *name)
{
    char path[160]{};
    return mediaFilePath(name, path, sizeof(path)) && removeFileIfExists(path);
}

bool listMediaFiles(MediaFileInfo *files, std::size_t maxFiles, std::size_t &count)
{
    count = 0U;
    if (!g_storageReady || files == nullptr || maxFiles == 0U) {
        return false;
    }
    DIR *dir = opendir(kStorageBasePath);
    if (dir == nullptr) {
        return false;
    }
    struct dirent *entry = nullptr;
    while ((entry = readdir(dir)) != nullptr && count < maxFiles) {
        MediaFileKind kind = MediaFileKind::Bmp;
        if (!mediaFileNameIsSupported(entry->d_name, &kind)) {
            continue;
        }
        if (std::strlen(entry->d_name) >= sizeof(files[count].name)) {
            continue;
        }
        std::size_t bytes = 0U;
        if (!mediaFileSize(entry->d_name, bytes)) {
            continue;
        }
        const std::size_t nameLen = std::strlen(entry->d_name);
        std::memcpy(files[count].name, entry->d_name, nameLen + 1U);
        files[count].bytes = bytes;
        files[count].kind = kind;
        ++count;
    }
    closedir(dir);
    std::sort(files, files + count, [](const MediaFileInfo &a, const MediaFileInfo &b) {
        if (a.kind != b.kind) {
            return a.kind == MediaFileKind::Gif;
        }
        return std::strcmp(a.name, b.name) < 0;
    });
    return true;
}

bool makeUniqueMediaFileName(const char *requestedName, MediaFileKind kind, char *name, std::size_t nameSize)
{
    if (name == nullptr || nameSize == 0U) {
        return false;
    }
    char base[24]{};
    sanitizeBaseName(requestedName, base, sizeof(base));
    const char *ext = supportedExtensionFromName(requestedName, kind);
    for (unsigned index = 0U; index < 1000U; ++index) {
        if (index == 0U) {
            std::snprintf(name, nameSize, "%s%s", base, ext);
        } else {
            std::snprintf(name, nameSize, "%.20s_%u%s", base, index, ext);
        }
        if (!mediaFileNameIsSupported(name)) {
            continue;
        }
        if (!mediaFileExists(name)) {
            return true;
        }
    }
    return false;
}

bool firstMediaFile(MediaFileKind kind, char *name, std::size_t nameSize)
{
    if (name == nullptr || nameSize == 0U) {
        return false;
    }
    MediaFileInfo files[kMaxMediaFiles]{};
    std::size_t count = 0U;
    if (!listMediaFiles(files, std::size(files), count)) {
        return false;
    }
    for (std::size_t i = 0U; i < count; ++i) {
        if (files[i].kind == kind) {
            std::snprintf(name, nameSize, "%s", files[i].name);
            return true;
        }
    }
    return false;
}

} // namespace wireless_serial
