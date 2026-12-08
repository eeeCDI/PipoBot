#pragma once

#include <Arduino.h>
#include <WiFi.h>
#include <esp_camera.h>
#include <esp_http_server.h>

namespace PipoCam {

constexpr const char *WIFI_NAME = "PipoBot";
constexpr const char *WIFI_PASSWORD = "pipobot123";
constexpr int WIFI_CHANNEL = 6;
constexpr int STREAM_PORT = 81;
constexpr uint32_t FRAME_INTERVAL_MS = 66;
constexpr int FOCUS_MAX = 50;

static httpd_handle_t pageServer = nullptr;
static httpd_handle_t streamServer = nullptr;
static bool flipped = false;

static const char PAGE[] = R"HTML(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>PipoBot camera</title>
<style>
body{margin:0;background:#111;color:#eee;font-family:system-ui,sans-serif;text-align:center}
h1{font-size:20px;margin:12px}
img{display:block;margin:auto;width:100%;max-width:960px;max-height:75vh;object-fit:contain;background:#000}
.bar{display:flex;gap:12px;justify-content:center;align-items:center;flex-wrap:wrap;padding:14px}
button,a{font-size:17px;padding:12px 22px;border:0;border-radius:8px;background:#f28c28;color:#111;text-decoration:none}
input{width:200px}
</style>
</head>
<body>
<h1>PipoBot live pipe view</h1>
<img id="view" alt="Live camera view">
<div class="bar">
<a href="/photo" download="pipobot.jpg">Save photo</a>
<button id="flip">Flip</button>
<label id="focusBox" hidden>Focus <input id="focus" type="range" min="0" max="50" value="0"></label>
</div>
<script>
const view=document.getElementById('view');
const focus=document.getElementById('focus');
const start=()=>{view.src='http://'+location.hostname+':81/stream?t='+Date.now()};
view.onerror=()=>setTimeout(start,1500);
document.getElementById('flip').onclick=()=>fetch('/flip');
focus.onchange=()=>fetch('/focus?v='+focus.value);
fetch('/info').then(r=>r.text()).then(t=>{document.getElementById('focusBox').hidden=t!=='OV5640'}).finally(start);
</script>
</body>
</html>)HTML";

static esp_err_t pageHandler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, PAGE, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t infoHandler(httpd_req_t *req) {
  sensor_t *sensor = esp_camera_sensor_get();
  const bool isOv5640 = sensor && sensor->id.PID == OV5640_PID;
  httpd_resp_set_type(req, "text/plain");
  return httpd_resp_sendstr(req, isOv5640 ? "OV5640" : "OTHER");
}

static esp_err_t photoHandler(httpd_req_t *req) {
  camera_fb_t *frame = esp_camera_fb_get();
  if (!frame) {
    return httpd_resp_send_500(req);
  }
  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=pipobot.jpg");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  const esp_err_t result = httpd_resp_send(req, reinterpret_cast<const char *>(frame->buf), frame->len);
  esp_camera_fb_return(frame);
  return result;
}

static esp_err_t flipHandler(httpd_req_t *req) {
  sensor_t *sensor = esp_camera_sensor_get();
  if (!sensor) {
    return httpd_resp_send_500(req);
  }
  flipped = !flipped;
  sensor->set_vflip(sensor, flipped);
  sensor->set_hmirror(sensor, flipped);
  return httpd_resp_sendstr(req, "OK");
}

static esp_err_t focusHandler(httpd_req_t *req) {
  char query[24] = "";
  char value[8] = "";
  sensor_t *sensor = esp_camera_sensor_get();
  if (!sensor || sensor->id.PID != OV5640_PID || httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
      httpd_query_key_value(query, "v", value, sizeof(value)) != ESP_OK) {
    return httpd_resp_send_500(req);
  }
  const int position = constrain(atoi(value), 0, FOCUS_MAX);
  sensor->set_reg(sensor, 0x3602, 0xFF, 0x00);
  sensor->set_reg(sensor, 0x3603, 0xFF, position);
  return httpd_resp_sendstr(req, "OK");
}

static esp_err_t streamHandler(httpd_req_t *req) {
  char header[80];
  esp_err_t result = httpd_resp_set_type(req, "multipart/x-mixed-replace;boundary=frame");
  while (result == ESP_OK) {
    const uint32_t startedAt = millis();
    camera_fb_t *frame = esp_camera_fb_get();
    if (!frame) {
      return ESP_FAIL;
    }
    const int length = snprintf(header, sizeof(header),
                                "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
                                static_cast<unsigned>(frame->len));
    result = httpd_resp_send_chunk(req, header, length);
    if (result == ESP_OK) {
      result = httpd_resp_send_chunk(req, reinterpret_cast<const char *>(frame->buf), frame->len);
    }
    esp_camera_fb_return(frame);
    if (result == ESP_OK) {
      result = httpd_resp_send_chunk(req, "\r\n", 2);
    }
    const uint32_t elapsed = millis() - startedAt;
    delay(elapsed < FRAME_INTERVAL_MS ? FRAME_INTERVAL_MS - elapsed : 1);
  }
  return result;
}

static bool startCamera() {
  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_pwdn = -1;
  config.pin_reset = -1;
  config.pin_xclk = 10;
  config.pin_sccb_sda = 40;
  config.pin_sccb_scl = 39;
  config.pin_d7 = 48;
  config.pin_d6 = 11;
  config.pin_d5 = 12;
  config.pin_d4 = 14;
  config.pin_d3 = 16;
  config.pin_d2 = 18;
  config.pin_d1 = 17;
  config.pin_d0 = 15;
  config.pin_vsync = 38;
  config.pin_href = 47;
  config.pin_pclk = 13;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.jpeg_quality = 12;
  if (psramFound()) {
    config.frame_size = FRAMESIZE_VGA;
    config.fb_location = CAMERA_FB_IN_PSRAM;
    config.fb_count = 2;
    config.grab_mode = CAMERA_GRAB_LATEST;
  } else {
    Serial.println("PSRAM is off: using a small picture. Set Tools > PSRAM > OPI PSRAM.");
    config.frame_size = FRAMESIZE_QVGA;
    config.fb_location = CAMERA_FB_IN_DRAM;
    config.fb_count = 1;
    config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  }
  const esp_err_t result = esp_camera_init(&config);
  if (result != ESP_OK) {
    Serial.printf("Camera not found (error 0x%x). Check the ribbon and the expansion board.\n", result);
    return false;
  }
  return true;
}

static void addRoute(httpd_handle_t server, const char *uri, esp_err_t (*handler)(httpd_req_t *)) {
  httpd_uri_t route = {};
  route.uri = uri;
  route.method = HTTP_GET;
  route.handler = handler;
  httpd_register_uri_handler(server, &route);
}

static bool startServers() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.core_id = 0;
  config.lru_purge_enable = true;
  if (httpd_start(&pageServer, &config) != ESP_OK) {
    return false;
  }
  addRoute(pageServer, "/", pageHandler);
  addRoute(pageServer, "/info", infoHandler);
  addRoute(pageServer, "/photo", photoHandler);
  addRoute(pageServer, "/flip", flipHandler);
  addRoute(pageServer, "/focus", focusHandler);

  config.server_port = STREAM_PORT;
  config.ctrl_port += 1;
  config.max_open_sockets = 2;
  if (httpd_start(&streamServer, &config) != ESP_OK) {
    return false;
  }
  addRoute(streamServer, "/stream", streamHandler);
  return true;
}

inline bool begin() {
  if (!startCamera()) {
    return false;
  }
  WiFi.mode(WIFI_AP);
  if (!WiFi.softAP(WIFI_NAME, WIFI_PASSWORD, WIFI_CHANNEL)) {
    Serial.println("Wi-Fi did not start.");
    return false;
  }
  WiFi.setTxPower(WIFI_POWER_11dBm);
  if (!startServers()) {
    Serial.println("Video server did not start.");
    return false;
  }
  Serial.printf("Camera ready. Wi-Fi: %s  Password: %s  Open: http://%s\n", WIFI_NAME, WIFI_PASSWORD,
                WiFi.softAPIP().toString().c_str());
  return true;
}

}
