#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/rtc.h>
#include <zephyr/logging/log.h>
#include <time.h>

LOG_MODULE_REGISTER(rtc_module, LOG_LEVEL_INF);

static const struct device *rtc_dev = DEVICE_DT_GET_ANY(zephyr_rtc_emul);

int rtc_initialize(void) {
    if (!device_is_ready(rtc_dev)) {
        LOG_ERR("RTC device not ready");
        return -ENODEV;
    }
    LOG_INF("RTC device initialized");
    return 0;
}

int rtc_set_time_from_epoch(uint32_t epoch_time) {
    if (!device_is_ready(rtc_dev)) {
        LOG_ERR("RTC device not ready");
        return -ENODEV;
    }

    time_t epoch = (time_t)epoch_time;
    struct tm *tm_time = gmtime(&epoch);

    if (!tm_time) {
        LOG_ERR("Failed to convert epoch to time structure");
        return -EINVAL;
    }

    struct rtc_time set_time = {
        .tm_year = tm_time->tm_year + 1900,
        .tm_mon = tm_time->tm_mon + 1,
        .tm_mday = tm_time->tm_mday,
        .tm_hour = tm_time->tm_hour,
        .tm_min = tm_time->tm_min,
        .tm_sec = tm_time->tm_sec
    };

    int err = rtc_set_time(rtc_dev, &set_time);
    if (err) {
        LOG_ERR("Failed to set RTC time: %d", err);
        return err;
    }

    LOG_INF("RTC time set successfully");
    return 0;
}

int rtc_get_current_time(struct rtc_time *current_time) {
    if (!device_is_ready(rtc_dev)) {
        LOG_ERR("RTC device not ready");
        return -ENODEV;
    }

    int err = rtc_get_time(rtc_dev, current_time);
    if (err) {
        LOG_ERR("Failed to get RTC time: %d", err);
        return err;
    }

    LOG_INF("RTC current time: %04d-%02d-%02d %02d:%02d:%02d",
            current_time->tm_year, current_time->tm_mon, current_time->tm_mday,
            current_time->tm_hour, current_time->tm_min, current_time->tm_sec);

    return 0;
}
