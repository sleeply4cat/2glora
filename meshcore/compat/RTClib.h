#pragma once
#include <cstdint>
#include <ctime>

class DateTime {
    struct tm utc{};
public:
    explicit DateTime(uint32_t at) {
        const time_t stamp = at;
        gmtime_r(&stamp, &utc);
    }
    int year() const { return utc.tm_year + 1900; }
    int month() const { return utc.tm_mon + 1; }
    int day() const { return utc.tm_mday; }
    int hour() const { return utc.tm_hour; }
    int minute() const { return utc.tm_min; }
    int second() const { return utc.tm_sec; }
};
