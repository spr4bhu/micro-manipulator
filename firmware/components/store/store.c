#include <string.h>
#include "nvs_flash.h"
#include "store.h"

static const char *const KEY[] = { "motor1", "motor2", "motor3" };

bool store_init(void)
{
    return nvs_flash_init() == ESP_OK;
}

bool store_load(int axis, cal_data_t *d)
{
    nvs_handle_t h;
    size_t size = sizeof *d;
    if (nvs_open("cal", NVS_READONLY, &h) != ESP_OK) {
        return false;
    }
    bool ok = nvs_get_blob(h, KEY[axis], d, &size) == ESP_OK && size == sizeof *d && d->version == CAL_VERSION;
    nvs_close(h);
    return ok;
}

bool store_save(int axis, const cal_data_t *d)
{
    static cal_data_t back;
    nvs_handle_t h;
    if (nvs_open("cal", NVS_READWRITE, &h) != ESP_OK) {
        return false;
    }
    bool ok = nvs_set_blob(h, KEY[axis], d, sizeof *d) == ESP_OK && nvs_commit(h) == ESP_OK;
    nvs_close(h);
    return ok && store_load(axis, &back) && !memcmp(&back, d, sizeof back);
}
