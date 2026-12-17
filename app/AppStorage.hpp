#ifndef WIRELESS_SERIAL_APP_STORAGE_HPP
#define WIRELESS_SERIAL_APP_STORAGE_HPP

#include <cstddef>
#include <cstdint>

namespace wireless_serial {

constexpr const char *kStorageBasePath = "/spiffs";
constexpr const char *kMediaGifPath = "/spiffs/media.gif";
constexpr const char *kMediaBmpPath = "/spiffs/media.bmp";
constexpr const char *kLvglGifPath = "S:/media.gif";
constexpr const char *kLvglBmpPath = "S:/media.bmp";
constexpr std::size_t kMediaFileNameSize = 40U;
constexpr std::size_t kMaxMediaFiles = 24U;

enum class MediaFileKind : std::uint8_t {
    Gif,
    Bmp,
};

struct MediaFileInfo {
    char name[kMediaFileNameSize]{};
    std::size_t bytes = 0U;
    MediaFileKind kind = MediaFileKind::Bmp;
};

bool initAssetStorage();
bool assetStorageReady();
bool mediaGifExists();
bool mediaBmpExists();
bool mediaGifSize(std::size_t &bytes);
bool mediaBmpSize(std::size_t &bytes);
bool deleteMediaGif();
bool deleteMediaBmp();
bool mediaStorageInfo(std::size_t &totalBytes, std::size_t &usedBytes);
bool mediaFileNameIsSupported(const char *name, MediaFileKind *kind = nullptr);
bool mediaFilePath(const char *name, char *path, std::size_t pathSize);
bool mediaLvglPath(const char *name, char *path, std::size_t pathSize);
bool mediaFileExists(const char *name);
bool mediaFileSize(const char *name, std::size_t &bytes);
bool deleteMediaFile(const char *name);
bool listMediaFiles(MediaFileInfo *files, std::size_t maxFiles, std::size_t &count);
bool makeUniqueMediaFileName(const char *requestedName, MediaFileKind kind, char *name, std::size_t nameSize);
bool firstMediaFile(MediaFileKind kind, char *name, std::size_t nameSize);

} // namespace wireless_serial

#endif /* WIRELESS_SERIAL_APP_STORAGE_HPP */
