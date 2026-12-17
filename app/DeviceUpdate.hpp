#pragma once

#include "OtaService.hpp"
#include "esp_http_server.h"
#include "freertos/FreeRTOS.h"

namespace wireless_serial {
class DeviceUpdate {
public:
    using Handler = esp_err_t (*)(httpd_req_t *);
    Status startWebUpdate(std::uint16_t port);
    Status registerGet(const char *uri, Handler fn) { return add(uri, HTTP_GET, fn); }
    Status registerPost(const char *uri, Handler fn) { return add(uri, HTTP_POST, fn); }
    OtaStatus status() const;
    Status rebootToUpdatedApp() const;
private:
    Status add(const char *uri, httpd_method_t method, Handler handler);
    esp_err_t upload(httpd_req_t *req);
    void publish(const OtaStatus &next);
    httpd_handle_t server_ = nullptr;
    OtaStatus state_{};
    mutable portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
};
}
