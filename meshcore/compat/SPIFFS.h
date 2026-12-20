#pragma once
#include "FS.h"

class SPIFFSClass : public fs::FS {
public:
    bool begin();
    bool format();
    size_t totalBytes();
    size_t usedBytes();
};

extern SPIFFSClass SPIFFS;
namespace fs { using SPIFFSFS = ::SPIFFSClass; }
