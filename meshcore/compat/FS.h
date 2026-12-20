#pragma once
#include <Arduino.h>
#include <dirent.h>
#include <memory>
#include <string>

#define FILE_READ "rb"
#define FILE_WRITE "wb"
#define FILE_APPEND "ab"

namespace fs {
class File : public Stream {
    std::shared_ptr<FILE> file;
    std::shared_ptr<DIR> directory;
    std::string filepath;
public:
    File() = default;
    File(const std::string &path, const char *mode);
    operator bool() const { return file || directory; }
    void close() { file.reset(); directory.reset(); }
    using Print::write;
    size_t write(const uint8_t *data, size_t size) override;
    size_t read(uint8_t *data, size_t size);
    size_t readBytes(uint8_t *data, size_t size) override { return read(data, size); }
    int read() override { return file ? fgetc(file.get()) : -1; }
    int available() override;
    int peek() override;
    bool sync() { return file && fflush(file.get()) == 0; }
    size_t size() const;
    bool seek(size_t offset) { return file && fseek(file.get(), offset, SEEK_SET) == 0; }
    bool isDirectory() const { return bool(directory); }
    const char *name() const;
    File openNextFile();
};

class FS {
public:
    File open(const char *path, const char *mode = FILE_READ, bool create = false);
    bool exists(const char *path);
    bool remove(const char *path);
    bool rename(const char *from, const char *to);
    bool mkdir(const char *path);
};
}
using fs::File;
