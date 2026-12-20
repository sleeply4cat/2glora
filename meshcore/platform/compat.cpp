#include <Arduino.h>
#include <SPIFFS.h>

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>
#include "driver/usb_serial_jtag.h"
#include "esp_random.h"
#include "bootloader_random.h"
#include "mbedtls/hmac_drbg.h"
#include "mbedtls/platform_util.h"
#include "esp_partition.h"
#include "esp_spiffs.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

BoardSerial Serial;
SPIFFSClass SPIFFS;
static constexpr const char *mount_path = "/mesh";
static constexpr const char *partition = "spiffs";

unsigned long millis() { return esp_timer_get_time() / 1000; }
void delay(unsigned long ms) { vTaskDelay(std::max<TickType_t>(1, pdMS_TO_TICKS(ms))); }
static mbedtls_hmac_drbg_context random_context;

void mesh_random_init()
{
    uint8_t seed[48];
    bootloader_random_enable();
    esp_fill_random(seed, sizeof(seed));
    bootloader_random_disable();
    mbedtls_hmac_drbg_init(&random_context);
    const int result = mbedtls_hmac_drbg_seed_buf(&random_context,
        mbedtls_md_info_from_type(MBEDTLS_MD_SHA256), seed, sizeof(seed));
    mbedtls_platform_zeroize(seed, sizeof(seed));
    if (result != 0) abort();
}

void mesh_random_bytes(uint8_t *out, size_t size)
{
    while (size) {
        const size_t length = std::min<size_t>(size, MBEDTLS_HMAC_DRBG_MAX_REQUEST);
        if (mbedtls_hmac_drbg_random(&random_context, out, length) != 0) abort();
        out += length;
        size -= length;
    }
}

void randomSeed(unsigned long) {}
long random(long first, long last)
{
    if (last <= first) return first;
    uint32_t value;
    mesh_random_bytes(reinterpret_cast<uint8_t *>(&value), sizeof(value));
    return first + value % (last - first);
}

size_t Print::printf(const char *format, ...)
{
    char stack[160];
    va_list args, second;
    va_start(args, format);
    va_copy(second, args);
    int size = vsnprintf(stack, sizeof(stack), format, args);
    va_end(args);
    size_t wrote = 0;
    if (size >= 0 && static_cast<size_t>(size) < sizeof(stack)) {
        wrote = write(reinterpret_cast<uint8_t *>(stack), size);
    } else if (size >= 0) {
        std::unique_ptr<char[]> buf(new (std::nothrow) char[size + 1]);
        if (buf) {
            vsnprintf(buf.get(), size + 1, format, second);
            wrote = write(reinterpret_cast<uint8_t *>(buf.get()), size);
        }
    }
    va_end(second);
    return wrote;
}

int BoardSerial::available()
{
    uint8_t value;
    if (pending < 0 && usb_serial_jtag_read_bytes(&value, 1, 0) == 1)
        pending = value;
    return pending >= 0;
}

int BoardSerial::read()
{
    if (!available()) return -1;
    int value = pending;
    pending = -1;
    return value;
}

size_t BoardSerial::write(const uint8_t *data, size_t size)
{
    int n = usb_serial_jtag_write_bytes(data, size, pdMS_TO_TICKS(50));
    return n > 0 ? static_cast<size_t>(n) : 0;
}

bool SPIFFSClass::begin()
{
    esp_vfs_spiffs_conf_t config = {
        .base_path = mount_path, .partition_label = partition, .max_files = 12,
        .format_if_mount_failed = false
    };
    if (esp_vfs_spiffs_register(&config) == ESP_OK)
        return true;
    const esp_partition_t *part = esp_partition_find_first(
        ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_SPIFFS, partition);
    if (!part)
        return false;
    uint8_t bytes[256];
    for (size_t offset = 0; offset < part->size; offset += sizeof(bytes)) {
        const size_t size = std::min(sizeof(bytes), size_t(part->size) - offset);
        if (esp_partition_read(part, offset, bytes, size) != ESP_OK ||
            std::any_of(bytes, bytes + size, [](uint8_t value) { return value != 0xff; }))
            return false;
    }
    return format() && esp_vfs_spiffs_register(&config) == ESP_OK;
}

bool SPIFFSClass::format() { return esp_spiffs_format(partition) == ESP_OK; }

size_t SPIFFSClass::totalBytes()
{
    size_t total = 0, used = 0;
    return esp_spiffs_info(partition, &total, &used) == ESP_OK ? total : 0;
}

size_t SPIFFSClass::usedBytes()
{
    size_t total = 0, used = 0;
    return esp_spiffs_info(partition, &total, &used) == ESP_OK ? used : 0;
}

using fs::File;
using fs::FS;

File::File(const std::string &path, const char *mode) : filepath(path)
{
    if (path == mount_path || path == std::string(mount_path) + "/") {
        if (auto *d = opendir(mount_path)) directory.reset(d, closedir);
    } else if (auto *f = fopen(path.c_str(), mode)) {
        file.reset(f, fclose);
    }
}

size_t File::write(const uint8_t *data, size_t size) { return file ? fwrite(data, 1, size, file.get()) : 0; }
size_t File::read(uint8_t *data, size_t size) { return file ? fread(data, 1, size, file.get()) : 0; }

int File::available()
{
    long offset = file ? ftell(file.get()) : -1;
    const size_t end = size();
    return offset >= 0 && static_cast<size_t>(offset) < end ? end - offset : 0;
}

int File::peek()
{
    int c = read();
    if (c >= 0) ungetc(c, file.get());
    return c;
}

size_t File::size() const
{
    struct stat status;
    return file && fstat(fileno(file.get()), &status) == 0 ? status.st_size : 0;
}

const char *File::name() const
{
    const auto start = filepath.rfind('/');
    return filepath.c_str() + (start == std::string::npos ? 0 : start + 1);
}

File File::openNextFile()
{
    if (!directory) return {};
    auto *entry = readdir(directory.get());
    if (!entry) return {};
    return File(std::string(mount_path) + "/" + entry->d_name, FILE_READ);
}

// Both upstream roles call their incompatible settings file /prefs.json.
// Keep using a legacy file only for its original role. In the pinned serializer
// the field immediately after the quoted name is "lat" or "pass", respectively.
static const char *rolePrefs()
{
    constexpr const char *own = MC_COMPANION ? "/companion.json" : "/repeater.json";
    if (access("/mesh/prefs.json", F_OK) != 0) return own;
    File legacy("/mesh/prefs.json", FILE_READ);
    char prefix[96]{};
    const size_t n = legacy.read(reinterpret_cast<uint8_t *>(prefix), sizeof(prefix) - 1);
    if (n < 9 || strncmp(prefix, "{name:\"", 7)) return own;
    for (size_t i = 7; i < n; ++i) {
        if (prefix[i] == '\\') {
            ++i;
        } else if (prefix[i] == '"') {
            const char *next = MC_COMPANION ? ",lat:" : ",pass:";
            if (!strncmp(prefix + i + 1, next, strlen(next))) return "/prefs.json";
            break;
        }
    }
    return own;
}

File FS::open(const char *path, const char *mode, bool)
{
    if (!strcmp(path, "/prefs.json")) {
        static const char *prefs = rolePrefs();
        path = prefs;
    }
    return File(std::string(mount_path) + path, mode);
}
bool FS::exists(const char *path) { return bool(open(path)); }
bool FS::remove(const char *path) { return unlink((std::string(mount_path) + path).c_str()) == 0; }
bool FS::rename(const char *from, const char *to)
{
    return ::rename((std::string(mount_path) + from).c_str(), (std::string(mount_path) + to).c_str()) == 0;
}
bool FS::mkdir(const char *path)
{
    // SPIFFS has flat names; a slash remains part of the filename.
    return path && path[0] == '/';
}
