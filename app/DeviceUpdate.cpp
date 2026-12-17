#include "DeviceUpdate.hpp"
#include "esp_app_desc.h"
#include "esp_ota_ops.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_system.h"
#include "freertos/task.h"
#include <algorithm>
#include <cstdio>
#include <cstring>

namespace wireless_serial {
namespace {
constexpr char page[] = R"html(<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>ESP32-C5 · 远程更新</title>
<style>
:root{font:15px system-ui,'Microsoft YaHei';color:#192738;background:#f4f7fa}
body{margin:0 auto;max-width:760px;padding:clamp(14px,4vw,40px)}
header,section,footer{display:flex;align-items:center;gap:14px;flex-wrap:wrap}
header{justify-content:space-between}h1{font-size:21px;margin:0}a{color:#1761bc}
main{margin:22px 0;border-block:1px solid #d7dfe6;padding:22px 0}
small{color:#576a7e}button,input::file-selector-button{font:inherit;padding:9px 15px;border-radius:8px;border:0;cursor:pointer}
button{background:#1268cc;color:white}button:disabled{background:#e3e9f0;color:#637183;cursor:default}
input{max-width:100%;flex:1;min-width:200px}progress{width:100%;height:9px;accent-color:#168270}
output{overflow-wrap:anywhere}footer{justify-content:space-between}
@media(prefers-color-scheme:dark){:root{color:#f1f5fa;background:#20252b}small,a{color:#aacaff}}
</style>
<header><h1>ESP32-C5 · 远程更新</h1><a href="/config">通信配置</a></header>
<p><small id="device">正在读取设备状态</small></p>
<main><section><input id="file" type="file" accept=".bin"><button id="send" disabled>更新固件</button></section>
<p><progress id="bar" max="100" value="0"></progress></p>
<footer><output id="result">请选择 C5 应用固件</output><strong id="percent">0%</strong></footer></main>
<script>
const get=id=>document.getElementById(id), file=get('file'), send=get('send'), result=get('result');
fetch('/api/ota/status').then(r=>r.json()).then(s=>get('device').textContent=`运行分区 ${s.runningPartition}    ·    更新分区 ${s.updatePartition}    ·    ${s.version}`).catch(()=>get('device').textContent='设备离线');
file.onchange=()=>{const f=file.files[0];send.disabled=!f;result.textContent=f?`${f.name}   ${(f.size/1024).toFixed(1)} KiB`:'请选择固件'};
send.onclick=()=>{const f=file.files[0];if(!f||!confirm(`写入 ${f.name} 并重启设备？`))return;
const req=new XMLHttpRequest();req.open('POST','/ota');req.setRequestHeader('Content-Type','application/octet-stream');
send.disabled=file.disabled=true;req.upload.onprogress=e=>{if(!e.lengthComputable)return;const pct=Math.floor(e.loaded*100/e.total);get('bar').value=pct;get('percent').textContent=pct+'%';result.textContent=pct===100?'设备校验中':'传输中'};
req.onloadend=()=>{if(req.status===200){result.textContent='校验通过，设备正在重启';setTimeout(()=>location.reload(),9000)}
else{result.textContent=req.responseText||'连接中断，请重新读取设备状态';file.disabled=send.disabled=false}};req.send(f)};
</script></html>)html";
}

OtaStatus DeviceUpdate::status() const {
    portENTER_CRITICAL(&lock_);
    auto snapshot = state_;
    portEXIT_CRITICAL(&lock_);
    return snapshot;
}
void DeviceUpdate::publish(const OtaStatus &next) {
    portENTER_CRITICAL(&lock_);
    state_ = next;
    portEXIT_CRITICAL(&lock_);
}
Status DeviceUpdate::add(const char *uri, httpd_method_t method, Handler handler) {
    httpd_uri_t route{};
    route.uri = uri;
    route.method = method;
    route.handler = handler;
    route.user_ctx = this;
    return httpd_register_uri_handler(server_, &route) == ESP_OK ? Status::Ok : Status::Error;
}
Status DeviceUpdate::startWebUpdate(std::uint16_t port) {
    if (server_) return Status::Ok;
    const auto *current = esp_ota_get_running_partition();
    const auto *next = esp_ota_get_next_update_partition(nullptr);
    if (!current || !next || current == next) return Status::Error;
    OtaStatus initial{};
    std::snprintf(initial.runningPartition,sizeof(initial.runningPartition),"%.15s",current->label);
    std::snprintf(initial.updatePartition,sizeof(initial.updatePartition),"%.15s",next->label);
    publish(initial);
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.max_uri_handlers = 24;
    cfg.stack_size = 12288;
    cfg.server_port = port;
    cfg.lru_purge_enable = true;
    const auto result = httpd_start(&server_, &cfg);
    if (result != ESP_OK) {
        ESP_LOGE("device_update", "HTTP start %s, largest internal block %lu", esp_err_to_name(result),
                 (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        return Status::Error;
    }
    const auto cancel = [this]() {
        httpd_stop(server_);
        server_ = nullptr;
        return Status::Error;
    };
    if (registerGet("/api/ota/status", [](httpd_req_t *r) {
        const auto s = static_cast<DeviceUpdate *>(r->user_ctx)->status();
        const auto *app = esp_app_get_description();
        const auto *target = esp_ota_get_next_update_partition(nullptr);
        char hash[sizeof(app->app_elf_sha256) * 2 + 1]{};
        constexpr char hex[] = "0123456789abcdef";
        for (size_t i = 0; i < sizeof(app->app_elf_sha256); ++i) {
            hash[2*i] = hex[app->app_elf_sha256[i] >> 4];
            hash[2*i+1] = hex[app->app_elf_sha256[i] & 15];
        }
        char body[768]{};
        const int length = std::snprintf(body,sizeof(body),
            "{\"started\":true,\"running\":%s,\"ready\":%s,\"failed\":%s,\"received\":%lu,\"total\":%lu,"
            "\"error\":%d,\"errorName\":\"%s\","
            "\"runningPartition\":\"%s\",\"updatePartition\":\"%s\",\"message\":\"%s\",\"version\":\"%.32s\","
            "\"project\":\"%.32s\",\"chipId\":%u,\"capacity\":%lu,\"elfSha256\":\"%s\"}",
            s.running?"true":"false",s.updateReady?"true":"false",s.failed?"true":"false",
            static_cast<unsigned long>(s.receivedBytes),static_cast<unsigned long>(s.totalBytes),
            s.failed ? ESP_FAIL : ESP_OK,s.failed ? "ESP_FAIL" : "ESP_OK",
            s.runningPartition,s.updatePartition,s.message,app->version,app->project_name,
            unsigned(CONFIG_IDF_FIRMWARE_CHIP_ID),static_cast<unsigned long>(target ? target->size : 0),hash);
        if (length < 0 || size_t(length) >= sizeof(body)) {
            return httpd_resp_send_err(r, HTTPD_500_INTERNAL_SERVER_ERROR, "Status too large");
        }
        httpd_resp_set_type(r,"application/json");
        return httpd_resp_sendstr(r,body);
    }) != Status::Ok) return cancel();
    if (registerPost("/ota", [](httpd_req_t *r) {
        return static_cast<DeviceUpdate *>(r->user_ctx)->upload(r);
    }) != Status::Ok) return cancel();
    return Status::Ok;
}
esp_err_t DeviceUpdate::upload(httpd_req_t *req) {
    auto s = status();
    char rebootHeader[8]{};
    const bool reboot = httpd_req_get_hdr_value_str(req,"X-OTA-Reboot",rebootHeader,sizeof(rebootHeader)) != ESP_OK
        || std::strcmp(rebootHeader,"0") != 0;
    const auto *target = esp_ota_get_next_update_partition(nullptr);
    constexpr size_t prefix = sizeof(esp_image_header_t)+sizeof(esp_image_segment_header_t)+sizeof(esp_app_desc_t);
    std::uint8_t block[2048];
    esp_ota_handle_t handle = 0;
    const auto fail = [&](const char *message) {
        if (handle) esp_ota_abort(handle);
        s.failed = true;
        s.running = false;
        std::snprintf(s.message,sizeof(s.message),"%s",message);
        publish(s);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, message);
        return ESP_FAIL;
    };
    if (!target || s.updateReady || req->content_len < prefix || req->content_len > target->size)
        return fail("Invalid image length or target");
    s.totalBytes = req->content_len;
    s.receivedBytes = 0;
    s.running = true;
    s.failed = false;
    std::snprintf(s.message,sizeof(s.message),"receiving");
    publish(s);
    size_t used = 0;
    while (s.receivedBytes < s.totalBytes) {
        const auto want = std::min<size_t>(sizeof(block)-used,s.totalBytes-s.receivedBytes-used);
        const int n = httpd_req_recv(req,reinterpret_cast<char *>(block)+used,want);
        if (n <= 0) return fail("Receive failed");
        used += n;
        if (!handle) {
            if (used < prefix) continue;
            esp_image_header_t header{};
            esp_app_desc_t desc{};
            std::memcpy(&header,block,sizeof(header));
            std::memcpy(&desc,block+prefix-sizeof(desc),sizeof(desc));
            if (header.magic != ESP_IMAGE_HEADER_MAGIC || header.chip_id != CONFIG_IDF_FIRMWARE_CHIP_ID ||
                desc.magic_word != ESP_APP_DESC_MAGIC_WORD ||
                std::strncmp(desc.project_name,esp_app_get_description()->project_name,sizeof(desc.project_name)))
                return fail("Choose a Wireless_Serial_Esp32c5 application image");
            if (esp_ota_begin(target,s.totalBytes,&handle) != ESP_OK) return fail("OTA begin failed");
        }
        if (esp_ota_write(handle,block,used) != ESP_OK) return fail("OTA write failed");
        s.receivedBytes += used;
        used = 0;
        publish(s);
    }
    const auto result = esp_ota_end(handle);
    handle = 0;
    if (result != ESP_OK || esp_ota_set_boot_partition(target) != ESP_OK) return fail("Image verification failed");
    s.running = false;
    s.updateReady = true;
    std::snprintf(s.message,sizeof(s.message),"ready");
    publish(s);
    httpd_resp_sendstr(req,"OK");
    if (!reboot) return ESP_OK;
    vTaskDelay(pdMS_TO_TICKS(500));
    return rebootToUpdatedApp() == Status::Ok ? ESP_OK : ESP_FAIL;
}
Status DeviceUpdate::rebootToUpdatedApp() const {
    if (!status().updateReady) return Status::Error;
    esp_restart();
    return Status::Ok;
}
}
