#include "wifi_mgr.h"
#include "led_status.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "lwip/ip4_addr.h"
#include "lwip/sockets.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <ctype.h>

static const char *TAG = "wifi_mgr";

#define NVS_NAMESPACE                "wand_cfg"
#define PORTAL_AP_SSID               "MagicWand-Setup"
#define PORTAL_AP_MAX_CONN           4
#define INITIAL_CONNECT_MAX_RETRIES  5
#define MAX_SCAN_RESULTS             20

#define WIFI_CONNECTED_BIT           BIT0
#define WIFI_PORTAL_BIT              BIT1

// RTC memory survives ESP32-S3 deep sleep for sub-500 ms fast reconnect
static RTC_DATA_ATTR bool s_rtc_cache_valid = false;
static RTC_DATA_ATTR uint8_t s_rtc_bssid[6] = {0};
static RTC_DATA_ATTR uint8_t s_rtc_channel = 0;

static EventGroupHandle_t s_wifi_events = NULL;
static esp_netif_t *s_sta_netif = NULL;
static esp_netif_t *s_ap_netif = NULL;
static esp_timer_handle_t s_reconnect_timer = NULL;
static httpd_handle_t s_httpd = NULL;
static TaskHandle_t s_dns_task_hdl = NULL;
static volatile bool s_dns_running = false;
static int s_dns_sock = -1;

static int s_retry_count = 0;
static bool s_has_connected_once = false;
static bool s_fast_connect_attempted = false;
static volatile bool s_sleeping = false;
static volatile bool s_portal_active = false;
static bool s_initialized = false;

static void start_provisioning_portal(void);
static void stop_provisioning_portal(void);

// =========================================================================
// NVS Helpers
// =========================================================================
static void init_nvs_safe(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_LOGW(TAG, "NVS partition issue (%s), erasing and re-initializing", esp_err_to_name(ret));
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
}

static bool nvs_read_str(const char *key, char *buf, size_t len)
{
    if (!buf || len == 0)
        return false;
    buf[0] = '\0';

    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK)
        return false;

    size_t req = len;
    esp_err_t err = nvs_get_str(h, key, buf, &req);
    nvs_close(h);
    return (err == ESP_OK && req > 1);
}

static void nvs_write_str_or_erase(nvs_handle_t h, const char *key, const char *val)
{
    if (val && val[0] != '\0')
        nvs_set_str(h, key, val);
    else
        nvs_erase_key(h, key);
}

static bool load_sta_credentials(char *ssid, size_t ssid_len, char *pass, size_t pass_len)
{
    if (!nvs_read_str("wifi_ssid", ssid, ssid_len))
        return false;
    nvs_read_str("wifi_pass", pass, pass_len);
    return (ssid[0] != '\0');
}

// =========================================================================
// Static IPv4 & RTC AP Cache
// =========================================================================
static void cache_current_ap_to_rtc(void)
{
    wifi_ap_record_t ap = {};
    if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK)
    {
        memcpy(s_rtc_bssid, ap.bssid, 6);
        s_rtc_channel = ap.primary;
        s_rtc_cache_valid = true;
    }
}

static void apply_optional_static_ip(esp_netif_t *netif)
{
    if (!netif)
        return;

    char ip_str[20] = {0};
    char gw_str[20] = {0};
    char nm_str[20] = {0};

    if (!nvs_read_str("static_ip", ip_str, sizeof(ip_str)) ||
        !nvs_read_str("static_gw", gw_str, sizeof(gw_str)) ||
        !nvs_read_str("static_nm", nm_str, sizeof(nm_str)))
    {
        esp_netif_dhcpc_start(netif);
        return;
    }

    esp_netif_ip_info_t ip_info = {};
    if (ip4addr_aton(ip_str, (ip4_addr_t *)&ip_info.ip) &&
        ip4addr_aton(gw_str, (ip4_addr_t *)&ip_info.gw) &&
        ip4addr_aton(nm_str, (ip4_addr_t *)&ip_info.netmask))
    {
        esp_netif_dhcpc_stop(netif);
        ESP_ERROR_CHECK(esp_netif_set_ip_info(netif, &ip_info));
        ESP_LOGI(TAG, "Configured static IP %s (skips DHCP wake latency)", ip_str);
    }
}

// =========================================================================
// URL / JSON Escaping Helpers for Embedded Provisioning Web UI
// =========================================================================
static int hex_val(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static void url_decode(const char *src, size_t src_len, char *dst, size_t dst_len)
{
    size_t di = 0;
    for (size_t si = 0; si < src_len && di + 1 < dst_len; si++)
    {
        if (src[si] == '+')
        {
            dst[di++] = ' ';
        }
        else if (src[si] == '%' && si + 2 < src_len)
        {
            int hi = hex_val(src[si + 1]);
            int lo = hex_val(src[si + 2]);
            if (hi >= 0 && lo >= 0)
            {
                dst[di++] = (char)((hi << 4) | lo);
                si += 2;
            }
            else
            {
                dst[di++] = src[si];
            }
        }
        else
        {
            dst[di++] = src[si];
        }
    }
    dst[di] = '\0';
}

static bool form_get_field(const char *body, const char *key, char *out, size_t out_len)
{
    if (!body || !key || !out || out_len == 0)
        return false;
    out[0] = '\0';

    size_t key_len = strlen(key);
    const char *p = body;
    while (*p)
    {
        const char *amp = strchr(p, '&');
        size_t pair_len = amp ? (size_t)(amp - p) : strlen(p);
        const char *eq = (const char *)memchr(p, '=', pair_len);
        if (eq && (size_t)(eq - p) == key_len && strncmp(p, key, key_len) == 0)
        {
            const char *val = eq + 1;
            size_t val_len = pair_len - key_len - 1;
            url_decode(val, val_len, out, out_len);
            return true;
        }
        if (!amp)
            break;
        p = amp + 1;
    }
    return false;
}

static size_t json_escape(const char *src, char *dst, size_t dst_len)
{
    size_t di = 0;
    for (size_t si = 0; src[si] != '\0' && di + 2 < dst_len; si++)
    {
        unsigned char c = (unsigned char)src[si];
        if (c == '"' || c == '\\')
        {
            if (di + 2 >= dst_len) break;
            dst[di++] = '\\';
            dst[di++] = (char)c;
        }
        else if (c >= 0x20 && c <= 0x7E)
        {
            dst[di++] = (char)c;
        }
    }
    dst[di] = '\0';
    return di;
}

static const char *authmode_str(wifi_auth_mode_t mode)
{
    switch (mode)
    {
    case WIFI_AUTH_OPEN:            return "Open";
    case WIFI_AUTH_WEP:             return "WEP";
    case WIFI_AUTH_WPA_PSK:         return "WPA";
    case WIFI_AUTH_WPA2_PSK:        return "WPA2";
    case WIFI_AUTH_WPA_WPA2_PSK:    return "WPA/WPA2";
    case WIFI_AUTH_WPA3_PSK:        return "WPA3";
    case WIFI_AUTH_WPA2_WPA3_PSK:   return "WPA2/WPA3";
    default:                        return "Secured";
    }
}

// =========================================================================
// Minimal Captive-Portal DNS Server (redirects all A queries -> 192.168.4.1)
// =========================================================================
static void dns_portal_task(void *arg)
{
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock < 0)
    {
        ESP_LOGW(TAG, "Captive DNS socket creation failed");
        s_dns_task_hdl = NULL;
        vTaskDelete(NULL);
        return;
    }
    s_dns_sock = sock;

    struct timeval tv = {.tv_sec = 0, .tv_usec = 500000};
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    struct sockaddr_in addr = {};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(53);
    addr.sin_addr.s_addr = htonl(INADDR_ANY);

    if (bind(sock, (struct sockaddr *)&addr, sizeof(addr)) != 0)
    {
        ESP_LOGW(TAG, "Captive DNS bind(:53) failed");
        close(sock);
        s_dns_sock = -1;
        s_dns_task_hdl = NULL;
        vTaskDelete(NULL);
        return;
    }

    uint8_t buf[256];
    while (s_dns_running)
    {
        struct sockaddr_in client = {};
        socklen_t clen = sizeof(client);
        int len = recvfrom(sock, buf, sizeof(buf) - 16, 0, (struct sockaddr *)&client, &clen);
        if (len < 12)
            continue;

        // Locate end of QNAME + QTYPE(2) + QCLASS(2)
        int idx = 12;
        while (idx < len && buf[idx] != 0)
        {
            idx += buf[idx] + 1;
        }
        idx += 5; // null label + qtype + qclass
        if (idx > len || idx + 16 > (int)sizeof(buf))
            continue;

        // Standard DNS response: QR=1, AA=1, RCODE=0, QDCOUNT=1, ANCOUNT=1
        buf[2] = 0x81;
        buf[3] = 0x80;
        buf[6] = 0x00;
        buf[7] = 0x01;
        buf[8] = 0x00;
        buf[9] = 0x00;
        buf[10] = 0x00;
        buf[11] = 0x00;

        // Answer RR pointing to QNAME at offset 12 -> 192.168.4.1
        static const uint8_t ans[16] = {
            0xC0, 0x0C,             // Name pointer to offset 12
            0x00, 0x01,             // Type A
            0x00, 0x01,             // Class IN
            0x00, 0x00, 0x00, 0x3C, // TTL 60s
            0x00, 0x04,             // RDLENGTH 4
            192, 168, 4, 1          // SoftAP default IP
        };
        memcpy(buf + idx, ans, sizeof(ans));
        sendto(sock, buf, idx + sizeof(ans), 0, (struct sockaddr *)&client, clen);
    }

    close(sock);
    s_dns_sock = -1;
    s_dns_task_hdl = NULL;
    vTaskDelete(NULL);
}

// =========================================================================
// Embedded Provisioning Web UI (HTML + JSON API)
// =========================================================================
static const char PORTAL_HTML[] =
    "<!DOCTYPE html><html><head><meta charset='utf-8'>"
    "<meta name='viewport' content='width=device-width,initial-scale=1'>"
    "<title>MagicWand Wi-Fi Setup</title>"
    "<style>"
    "body{font-family:system-ui,-apple-system,sans-serif;background:#0f172a;color:#e2e8f0;margin:0;padding:16px}"
    ".card{max-width:460px;margin:0 auto;background:#1e293b;border-radius:12px;padding:20px;box-shadow:0 8px 24px rgba(0,0,0,.4)}"
    "h1{margin:0 0 6px;font-size:1.35rem;color:#38bdf8}"
    "p.sub{margin:0 0 16px;font-size:.9rem;color:#94a3b8}"
    "label{display:block;font-size:.85rem;margin:10px 0 4px;color:#cbd5e1}"
    "input{width:100%;box-sizing:border-box;padding:10px;border-radius:8px;border:1px solid #334155;background:#0f172a;color:#f8fafc;font-size:.95rem}"
    "button{cursor:pointer;border:0;border-radius:8px;padding:10px 14px;font-size:.95rem;font-weight:600}"
    ".btn-primary{background:#0284c7;color:#fff;width:100%;margin-top:16px}"
    ".btn-scan{background:#334155;color:#e2e8f0;width:100%;margin-bottom:10px}"
    ".net{display:flex;justify-content:space-between;align-items:center;padding:9px 10px;border-radius:8px;background:#0f172a;margin-bottom:6px;cursor:pointer;border:1px solid #334155}"
    ".net:hover{border-color:#38bdf8}"
    ".meta{font-size:.8rem;color:#94a3b8}"
    "details{margin-top:14px;border-top:1px solid #334155;padding-top:10px}"
    "summary{cursor:pointer;color:#94a3b8;font-size:.9rem}"
    "#msg{margin-top:12px;padding:10px;border-radius:8px;display:none;font-size:.9rem}"
    ".ok{background:#064e3b;color:#a7f3d0}.err{background:#7f1d1d;color:#fecaca}"
    "</style></head><body><div class='card'>"
    "<h1>MagicWand Setup</h1>"
    "<p class='sub'>Select a 2.4 GHz Wi-Fi network to connect your wand.</p>"
    "<button type='button' class='btn-scan' id='scanBtn' onclick='scan()'>Scan Wi-Fi Networks</button>"
    "<div id='nets'></div>"
    "<form id='cfgForm' method='POST' action='/save'>"
    "<label>Wi-Fi SSID</label><input id='ssid' name='ssid' maxlength='32' required placeholder='Network name'>"
    "<label>Wi-Fi Password</label><input id='pass' name='pass' type='password' maxlength='64' placeholder='Leave blank for open network'>"
    "<details><summary>Home Assistant MQTT, Capture Server &amp; Static IP (Optional)</summary>"
    "<label>MQTT Broker URI</label><input id='mqtt_uri' name='mqtt_uri' value='mqtt://192.168.2.145:1883' placeholder='mqtt://192.168.2.145:1883'>"
    "<label>MQTT Username</label><input id='mqtt_user' name='mqtt_user' placeholder='Optional'>"
    "<label>MQTT Password</label><input id='mqtt_pass' name='mqtt_pass' type='password' placeholder='Optional'>"
    "<label>Training Capture Server IP</label><input id='cap_host' name='cap_host' value='192.168.1.198' placeholder='192.168.1.198'>"
    "<label>Training Capture Port</label><input id='cap_port' name='cap_port' type='number' value='5000' placeholder='5000'>"
    "<label>Static IPv4 (fast wake)</label><input id='static_ip' name='static_ip' value='192.168.2.71' placeholder='Optional e.g. 192.168.2.71'>"
    "<label>Static Gateway</label><input id='static_gw' name='static_gw' value='192.168.2.1' placeholder='Optional e.g. 192.168.2.1'>"
    "<label>Static Netmask</label><input id='static_nm' name='static_nm' value='255.255.255.0' placeholder='Optional e.g. 255.255.255.0'>"
    "</details>"
    "<button type='submit' class='btn-primary'>Save &amp; Connect</button>"
    "</form><div id='msg'></div></div>"
    "<script>"
    "function esc(s){return s.replace(/[&<>\"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','\"':'&quot;',\"'\":'&#39;'}[c]));}"
    "async function loadCfg(){try{const r=await fetch('/config');const c=await r.json();"
    "['ssid','mqtt_uri','mqtt_user','cap_host','cap_port','static_ip','static_gw','static_nm'].forEach(k=>{if(c[k])document.getElementById(k).value=c[k];});}catch(e){}}"
    "async function scan(){const b=document.getElementById('scanBtn'),d=document.getElementById('nets');"
    "b.disabled=true;b.textContent='Scanning...';d.innerHTML='';"
    "try{const r=await fetch('/scan');const list=await r.json();"
    "if(!list.length){d.innerHTML='<p class=sub>No 2.4 GHz networks found.</p>';}else{"
    "list.forEach(n=>{const el=document.createElement('div');el.className='net';"
    "el.innerHTML='<span>'+esc(n.ssid)+'</span><span class=meta>'+n.rssi+' dBm &middot; '+esc(n.auth)+'</span>';"
    "el.onclick=()=>{document.getElementById('ssid').value=n.ssid;document.getElementById('pass').focus();};"
    "d.appendChild(el);});}}catch(e){d.innerHTML='<p class=sub>Scan failed. Try again.</p>';}"
    "b.disabled=false;b.textContent='Rescan Wi-Fi Networks';}"
    "document.getElementById('cfgForm').onsubmit=async e=>{e.preventDefault();const m=document.getElementById('msg');"
    "m.style.display='block';m.className='ok';m.textContent='Saving and connecting...';"
    "const body=new URLSearchParams(new FormData(e.target)).toString();"
    "try{const r=await fetch('/save',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body});"
    "const t=await r.text();m.className=r.ok?'ok':'err';m.textContent=t;}catch(err){m.className='ok';m.textContent='Saved! Wand is rebooting to connect...';}};"
    "loadCfg();scan();"
    "</script></body></html>";

static esp_err_t http_root_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, PORTAL_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t http_config_handler(httpd_req_t *req)
{
    char ssid[36] = {0}, mqtt_uri[128] = {0}, mqtt_user[64] = {0};
    char cap_host[64] = {0}, sip[20] = {0}, sgw[20] = {0}, snm[20] = {0};
    uint16_t cap_port = 5000;

    nvs_read_str("wifi_ssid", ssid, sizeof(ssid));
    wifi_mgr_get_mqtt_uri(mqtt_uri, sizeof(mqtt_uri));
    nvs_read_str("mqtt_user", mqtt_user, sizeof(mqtt_user));
    wifi_mgr_get_capture_server(cap_host, sizeof(cap_host), &cap_port);
    nvs_read_str("static_ip", sip, sizeof(sip));
    nvs_read_str("static_gw", sgw, sizeof(sgw));
    nvs_read_str("static_nm", snm, sizeof(snm));

    char e_ssid[72], e_mqtt[256], e_user[128], e_host[128];
    json_escape(ssid, e_ssid, sizeof(e_ssid));
    json_escape(mqtt_uri, e_mqtt, sizeof(e_mqtt));
    json_escape(mqtt_user, e_user, sizeof(e_user));
    json_escape(cap_host, e_host, sizeof(e_host));

    char *resp = (char *)malloc(1024);
    if (!resp)
        return httpd_resp_send_500(req);

    snprintf(resp, 1024,
             "{\"ssid\":\"%s\",\"mqtt_uri\":\"%s\",\"mqtt_user\":\"%s\","
             "\"cap_host\":\"%s\",\"cap_port\":%u,"
             "\"static_ip\":\"%s\",\"static_gw\":\"%s\",\"static_nm\":\"%s\"}",
             e_ssid, e_mqtt, e_user, e_host, (unsigned)cap_port, sip, sgw, snm);

    httpd_resp_set_type(req, "application/json");
    esp_err_t err = httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
    free(resp);
    return err;
}

static esp_err_t http_scan_handler(httpd_req_t *req)
{
    wifi_scan_config_t scan_cfg = {};
    scan_cfg.show_hidden = false;
    scan_cfg.scan_type = WIFI_SCAN_TYPE_ACTIVE;

    esp_wifi_disconnect();
    esp_err_t err = esp_wifi_scan_start(&scan_cfg, true);
    if (err != ESP_OK)
    {
        ESP_LOGW(TAG, "Wi-Fi scan failed: %s", esp_err_to_name(err));
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_send(req, "[]", 2);
    }

    uint16_t ap_num = MAX_SCAN_RESULTS;
    wifi_ap_record_t *recs = (wifi_ap_record_t *)calloc(MAX_SCAN_RESULTS, sizeof(wifi_ap_record_t));
    if (!recs)
        return httpd_resp_send_500(req);

    if (esp_wifi_scan_get_ap_records(&ap_num, recs) != ESP_OK)
        ap_num = 0;

    char *json = (char *)malloc(3072);
    if (!json)
    {
        free(recs);
        return httpd_resp_send_500(req);
    }

    size_t off = 0;
    json[off++] = '[';
    bool first = true;

    for (uint16_t i = 0; i < ap_num; i++)
    {
        const char *ssid_raw = (const char *)recs[i].ssid;
        if (ssid_raw[0] == '\0')
            continue;

        // Deduplicate same SSID (keep strongest RSSI, as ESP-IDF sorts descending by RSSI)
        bool dup = false;
        for (uint16_t j = 0; j < i; j++)
        {
            if (strcmp((const char *)recs[j].ssid, ssid_raw) == 0)
            {
                dup = true;
                break;
            }
        }
        if (dup)
            continue;

        char esc_ssid[72];
        json_escape(ssid_raw, esc_ssid, sizeof(esc_ssid));

        int n = snprintf(json + off, 3072 - off - 2,
                         "%s{\"ssid\":\"%s\",\"rssi\":%d,\"auth\":\"%s\"}",
                         first ? "" : ",", esc_ssid, recs[i].rssi, authmode_str(recs[i].authmode));
        if (n <= 0 || off + (size_t)n >= 3070)
            break;
        off += (size_t)n;
        first = false;
    }

    json[off++] = ']';
    json[off] = '\0';

    free(recs);
    httpd_resp_set_type(req, "application/json");
    esp_err_t send_err = httpd_resp_send(req, json, (ssize_t)off);
    free(json);
    return send_err;
}

static void delayed_restart_cb(void *arg)
{
    esp_restart();
}

static esp_err_t http_save_handler(httpd_req_t *req)
{
    if (req->content_len <= 0 || req->content_len > 1024)
    {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid form size");
        return ESP_OK;
    }

    char *body = (char *)malloc((size_t)req->content_len + 1);
    if (!body)
        return httpd_resp_send_500(req);

    int total = 0;
    while (total < req->content_len)
    {
        int r = httpd_req_recv(req, body + total, req->content_len - total);
        if (r <= 0)
        {
            free(body);
            return ESP_FAIL;
        }
        total += r;
    }
    body[total] = '\0';

    char ssid[36] = {0}, pass[68] = {0};
    char mqtt_uri[128] = {0}, mqtt_user[64] = {0}, mqtt_pass[64] = {0};
    char cap_host[64] = {0}, cap_port_str[12] = {0};
    char sip[20] = {0}, sgw[20] = {0}, snm[20] = {0};

    form_get_field(body, "ssid", ssid, sizeof(ssid));
    form_get_field(body, "pass", pass, sizeof(pass));
    form_get_field(body, "mqtt_uri", mqtt_uri, sizeof(mqtt_uri));
    form_get_field(body, "mqtt_user", mqtt_user, sizeof(mqtt_user));
    form_get_field(body, "mqtt_pass", mqtt_pass, sizeof(mqtt_pass));
    form_get_field(body, "cap_host", cap_host, sizeof(cap_host));
    form_get_field(body, "cap_port", cap_port_str, sizeof(cap_port_str));
    form_get_field(body, "static_ip", sip, sizeof(sip));
    form_get_field(body, "static_gw", sgw, sizeof(sgw));
    form_get_field(body, "static_nm", snm, sizeof(snm));
    free(body);

    if (ssid[0] == '\0')
    {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "SSID is required");
        return ESP_OK;
    }

    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK)
    {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Failed to open NVS");
        return ESP_OK;
    }

    nvs_set_str(h, "wifi_ssid", ssid);
    nvs_set_str(h, "wifi_pass", pass);
    nvs_write_str_or_erase(h, "mqtt_uri", mqtt_uri);
    nvs_write_str_or_erase(h, "mqtt_user", mqtt_user);
    if (mqtt_pass[0] != '\0')
        nvs_set_str(h, "mqtt_pass", mqtt_pass);
    else if (mqtt_user[0] == '\0')
        nvs_erase_key(h, "mqtt_pass");

    nvs_write_str_or_erase(h, "cap_host", cap_host);
    if (cap_port_str[0] != '\0')
    {
        int p = atoi(cap_port_str);
        if (p > 0 && p <= 65535)
            nvs_set_u16(h, "cap_port", (uint16_t)p);
    }
    nvs_write_str_or_erase(h, "static_ip", sip);
    nvs_write_str_or_erase(h, "static_gw", sgw);
    nvs_write_str_or_erase(h, "static_nm", snm);

    err = nvs_commit(h);
    nvs_close(h);

    if (err != ESP_OK)
    {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "NVS commit failed");
        return ESP_OK;
    }

    // Clear stale RTC AP cache so the wand connects cleanly to the new SSID
    s_rtc_cache_valid = false;
    s_rtc_channel = 0;

    ESP_LOGI(TAG, "Saved new Wi-Fi credentials for SSID '%s'; rebooting in 1.2 s...", ssid);
    httpd_resp_set_type(req, "text/plain");
    httpd_resp_sendstr(req, "Settings saved! MagicWand is restarting to connect to your Wi-Fi...");

    esp_timer_handle_t restart_timer = NULL;
    esp_timer_create_args_t targs = {};
    targs.callback = delayed_restart_cb;
    targs.name = "portal_reboot";
    if (esp_timer_create(&targs, &restart_timer) == ESP_OK)
    {
        esp_timer_start_once(restart_timer, 1200000ULL);
    }

    return ESP_OK;
}

static esp_err_t http_captive_redirect_handler(httpd_req_t *req, httpd_err_code_t err)
{
    (void)err;
    httpd_resp_set_status(req, "302 Temporary Redirect");
    httpd_resp_set_hdr(req, "Location", "http://192.168.4.1/");
    return httpd_resp_send(req, "Redirecting to MagicWand Setup", HTTPD_RESP_USE_STRLEN);
}

static void start_provisioning_portal(void)
{
    if (s_portal_active || s_sleeping)
        return;

    ESP_LOGW(TAG, "Starting Wi-Fi provisioning SoftAP '%s' (open http://192.168.4.1/)", PORTAL_AP_SSID);
    s_portal_active = true;
    xEventGroupSetBits(s_wifi_events, WIFI_PORTAL_BIT);
    led_status_set(WAND_LED_PROVISIONING);

    if (s_reconnect_timer)
        esp_timer_stop(s_reconnect_timer);

    if (!s_ap_netif)
        s_ap_netif = esp_netif_create_default_wifi_ap();

    wifi_config_t ap_cfg = {};
    strncpy((char *)ap_cfg.ap.ssid, PORTAL_AP_SSID, sizeof(ap_cfg.ap.ssid) - 1);
    ap_cfg.ap.ssid_len = (uint8_t)strlen(PORTAL_AP_SSID);
    ap_cfg.ap.channel = 1;
    ap_cfg.ap.max_connection = PORTAL_AP_MAX_CONN;
    ap_cfg.ap.authmode = WIFI_AUTH_OPEN;

    // APSTA mode allows scanning nearby SSIDs while hosting the SoftAP Web UI
    esp_wifi_disconnect();
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap_cfg));
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));

    if (!s_httpd)
    {
        httpd_config_t hcfg = HTTPD_DEFAULT_CONFIG();
        hcfg.stack_size = 6144;
        hcfg.max_uri_handlers = 8;
        hcfg.lru_purge_enable = true;

        if (httpd_start(&s_httpd, &hcfg) == ESP_OK)
        {
            const httpd_uri_t uri_root = {
                .uri = "/", .method = HTTP_GET, .handler = http_root_handler, .user_ctx = NULL
            };
            const httpd_uri_t uri_scan = {
                .uri = "/scan", .method = HTTP_GET, .handler = http_scan_handler, .user_ctx = NULL
            };
            const httpd_uri_t uri_cfg = {
                .uri = "/config", .method = HTTP_GET, .handler = http_config_handler, .user_ctx = NULL
            };
            const httpd_uri_t uri_save = {
                .uri = "/save", .method = HTTP_POST, .handler = http_save_handler, .user_ctx = NULL
            };
            httpd_register_uri_handler(s_httpd, &uri_root);
            httpd_register_uri_handler(s_httpd, &uri_scan);
            httpd_register_uri_handler(s_httpd, &uri_cfg);
            httpd_register_uri_handler(s_httpd, &uri_save);
            httpd_register_err_handler(s_httpd, HTTPD_404_NOT_FOUND, http_captive_redirect_handler);
        }
        else
        {
            ESP_LOGE(TAG, "Failed to start provisioning HTTP server");
        }
    }

    if (!s_dns_task_hdl)
    {
        s_dns_running = true;
        xTaskCreatePinnedToCore(dns_portal_task, "portal_dns", 3072, NULL, 3, &s_dns_task_hdl, 0);
    }
}

static void stop_provisioning_portal(void)
{
    s_dns_running = false;
    if (s_httpd)
    {
        httpd_stop(s_httpd);
        s_httpd = NULL;
    }
    s_portal_active = false;
    if (s_wifi_events)
        xEventGroupClearBits(s_wifi_events, WIFI_PORTAL_BIT);
}

// =========================================================================
// STA Reconnect & Event Handling
// =========================================================================
static void reconnect_timer_cb(void *arg)
{
    if (s_sleeping || s_portal_active)
        return;

    ESP_LOGI(TAG, "Attempting Wi-Fi reconnect (attempt %d)...", s_retry_count);
    esp_wifi_connect();
}

static void schedule_reconnect(void)
{
    if (s_sleeping || s_portal_active || !s_reconnect_timer)
        return;

    static const uint32_t backoff_ms[] = {500, 1000, 2000, 4000, 8000, 15000};
    int idx = s_retry_count;
    if (idx >= (int)(sizeof(backoff_ms) / sizeof(backoff_ms[0])))
        idx = (int)(sizeof(backoff_ms) / sizeof(backoff_ms[0])) - 1;
    uint32_t delay_ms = backoff_ms[idx];
    s_retry_count++;

    esp_timer_stop(s_reconnect_timer);
    esp_timer_start_once(s_reconnect_timer, (uint64_t)delay_ms * 1000ULL);
}

static void wifi_event_handler(void *arg,
                               esp_event_base_t event_base,
                               int32_t event_id,
                               void *event_data)
{
    if (event_base == WIFI_EVENT)
    {
        switch (event_id)
        {
        case WIFI_EVENT_STA_START:
            if (!s_portal_active)
            {
                ESP_LOGI(TAG, "WIFI_EVENT_STA_START -> connecting");
                esp_wifi_connect();
            }
            break;

        case WIFI_EVENT_STA_CONNECTED:
            cache_current_ap_to_rtc();
            break;

        case WIFI_EVENT_STA_DISCONNECTED:
            xEventGroupClearBits(s_wifi_events, WIFI_CONNECTED_BIT);
            if (s_sleeping || s_portal_active)
                break;

            // If fast BSSID/channel connect failed on the first try, fall back to full scan
            if (s_fast_connect_attempted && s_retry_count == 0)
            {
                ESP_LOGW(TAG, "Fast BSSID/channel reconnect failed; falling back to full scan");
                s_rtc_cache_valid = false;
                s_fast_connect_attempted = false;

                wifi_config_t cfg = {};
                if (esp_wifi_get_config(WIFI_IF_STA, &cfg) == ESP_OK)
                {
                    cfg.sta.bssid_set = false;
                    cfg.sta.channel = 0;
                    cfg.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
                    esp_wifi_set_config(WIFI_IF_STA, &cfg);
                }
            }

            // If we have never connected since boot and exhausted initial retries,
            // fall back automatically to SoftAP Web UI so the user can pick a new SSID.
            // (If we already connected earlier in this session, keep backing off so a
            // transient router reboot doesn't hijack the wand into AP mode.)
            if (!s_has_connected_once && s_retry_count >= INITIAL_CONNECT_MAX_RETRIES)
            {
                ESP_LOGW(TAG, "Unable to connect after %d attempts -> launching SoftAP setup portal",
                         s_retry_count);
                start_provisioning_portal();
                break;
            }

            ESP_LOGW(TAG, "Wi-Fi disconnected (attempt %d); scheduling backoff reconnect", s_retry_count + 1);
            schedule_reconnect();
            break;

        default:
            break;
        }
    }
    else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP)
    {
        ip_event_got_ip_t *ev = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&ev->ip_info.ip));
        s_retry_count = 0;
        s_has_connected_once = true;
        s_fast_connect_attempted = false;
        cache_current_ap_to_rtc();
        xEventGroupSetBits(s_wifi_events, WIFI_CONNECTED_BIT);
    }
}

// =========================================================================
// Public API
// =========================================================================
esp_err_t wifi_mgr_init(bool force_portal)
{
    if (s_initialized)
        return ESP_OK;

    init_nvs_safe();

    s_wifi_events = xEventGroupCreate();
    configASSERT(s_wifi_events != NULL);

    esp_timer_create_args_t timer_args = {};
    timer_args.callback = reconnect_timer_cb;
    timer_args.name = "wifi_reconn";
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &s_reconnect_timer));

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    s_sta_netif = esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL));

    char ssid[36] = {0};
    char pass[68] = {0};
    bool has_creds = !force_portal && load_sta_credentials(ssid, sizeof(ssid), pass, sizeof(pass));

    if (!has_creds)
    {
        ESP_LOGW(TAG, "%s -> starting SoftAP provisioning portal",
                 force_portal ? "force_portal requested" : "No Wi-Fi credentials stored in NVS");
        s_ap_netif = esp_netif_create_default_wifi_ap();
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
        ESP_ERROR_CHECK(esp_wifi_start());
        start_provisioning_portal();
    }
    else
    {
        apply_optional_static_ip(s_sta_netif);

        wifi_config_t wifi_config = {};
        strncpy((char *)wifi_config.sta.ssid, ssid, sizeof(wifi_config.sta.ssid) - 1);
        strncpy((char *)wifi_config.sta.password, pass, sizeof(wifi_config.sta.password) - 1);
        wifi_config.sta.pmf_cfg.capable = true;
        wifi_config.sta.pmf_cfg.required = false;
        wifi_config.sta.listen_interval = 3;

        if (s_rtc_cache_valid && s_rtc_channel > 0)
        {
            memcpy(wifi_config.sta.bssid, s_rtc_bssid, 6);
            wifi_config.sta.bssid_set = true;
            wifi_config.sta.channel = s_rtc_channel;
            wifi_config.sta.scan_method = WIFI_FAST_SCAN;
            s_fast_connect_attempted = true;
            ESP_LOGI(TAG, "Connecting to '%s' using RTC-cached channel %u", ssid, s_rtc_channel);
        }
        else
        {
            wifi_config.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
            wifi_config.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
            ESP_LOGI(TAG, "Connecting to saved SSID '%s'", ssid);
        }

        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
        ESP_ERROR_CHECK(esp_wifi_start());
        ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_MAX_MODEM));
    }

    s_initialized = true;
    return ESP_OK;
}

bool wifi_mgr_wait_connected(TickType_t timeout_ticks)
{
    if (!s_wifi_events)
        return false;

    EventBits_t bits = xEventGroupWaitBits(
        s_wifi_events,
        WIFI_CONNECTED_BIT,
        pdFALSE,
        pdTRUE,
        timeout_ticks);

    return (bits & WIFI_CONNECTED_BIT) != 0;
}

bool wifi_mgr_is_connected(void)
{
    if (!s_wifi_events)
        return false;
    return (xEventGroupGetBits(s_wifi_events) & WIFI_CONNECTED_BIT) != 0;
}

bool wifi_mgr_is_portal_active(void)
{
    return s_portal_active;
}

int wifi_mgr_get_rssi(void)
{
    if (!wifi_mgr_is_connected())
        return 0;

    wifi_ap_record_t info = {};
    if (esp_wifi_sta_get_ap_info(&info) == ESP_OK)
        return info.rssi;
    return 0;
}

void wifi_mgr_prepare_deep_sleep(void)
{
    s_sleeping = true;
    if (s_reconnect_timer)
        esp_timer_stop(s_reconnect_timer);

    if (s_portal_active)
        stop_provisioning_portal();

    cache_current_ap_to_rtc();
    esp_wifi_disconnect();
    esp_wifi_stop();
}

void wifi_mgr_get_mqtt_uri(char *buf, size_t buf_len)
{
    if (!buf || buf_len == 0)
        return;

    if (nvs_read_str("mqtt_uri", buf, buf_len))
        return;

    snprintf(buf, buf_len, "mqtt://192.168.2.145:1883");
}

void wifi_mgr_get_mqtt_credentials(char *user_buf, size_t user_len,
                                   char *pass_buf, size_t pass_len)
{
    if (user_buf && user_len > 0)
        nvs_read_str("mqtt_user", user_buf, user_len);
    if (pass_buf && pass_len > 0)
        nvs_read_str("mqtt_pass", pass_buf, pass_len);
}

void wifi_mgr_get_capture_server(char *host_buf, size_t host_len, uint16_t *port_out)
{
    if (host_buf && host_len > 0)
    {
        if (!nvs_read_str("cap_host", host_buf, host_len))
            snprintf(host_buf, host_len, "192.168.1.198");
    }

    if (port_out)
    {
        uint16_t port = 5000;
        nvs_handle_t h;
        if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK)
        {
            nvs_get_u16(h, "cap_port", &port);
            nvs_close(h);
        }
        *port_out = port;
    }
}
