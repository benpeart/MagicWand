// Wi-Fi manager: the wand's web server (settings page and firmware upload), the
// setup portal's captive DNS, the optional static IP, and the public networking
// API. Settings live in wand_settings; the station connection itself is run by
// wifi_supervisor.cpp. See wifi_mgr.h, docs/wifi_design.md and docs/ota_updates.md.
//
// One web server on port 80 serves the same pages in two situations:
//   - Setup portal open: to phones on the MagicWand-Setup network (no further
//     password: joining that network already needed the portal password), plus
//     captive-portal redirects.
//   - On USB power and online (setting "Web access on USB power"): to the home
//     network at http://<wand IP>/, every page behind the portal password.
// Otherwise it is off, so the wand can sleep.
#include "wifi_mgr.h"
#include "wifi_supervisor.h"
#include "wand_settings.h"
#include "settings_rules.h"
#include "wifi_policy.h"
#include "battery_fg.h"
#include "ota_update.h"
#include "usb_log.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "nvs_flash.h"
#include "lwip/ip4_addr.h"
#include "lwip/sockets.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>

static const char *TAG = "wifi_mgr";

#define MAX_SCAN_RESULTS     20
#define MAX_FORM_BYTES       3072

static esp_netif_t *s_sta_netif = NULL;
static esp_netif_t *s_ap_netif = NULL;
static httpd_handle_t s_httpd = NULL;
static TaskHandle_t s_dns_task_hdl = NULL;
static volatile bool s_dns_running = false;
static bool s_initialized = false;

// Why the web server is running (it runs while either is true).
static SemaphoreHandle_t s_web_lock = NULL;
static bool s_web_portal = false;   // Setup portal open
static bool s_web_lan = false;      // USB power + online + "Web access on USB power"

// =========================================================================
// Optional static IPv4
// =========================================================================
// DHCP with "restore last IP" (plus a router DHCP reservation) is the default
// fast path. A static address is an advanced option for networks where even
// that is too slow; it needs DNS too, or a hostname broker URI would fail.
static void apply_optional_static_ip(esp_netif_t *netif)
{
    const wand_settings_t *cfg = wand_settings_get();
    if (cfg->static_ip[0] == '\0')
        return; // DHCP (the netif default); wand_settings guarantees all-or-nothing

    esp_netif_ip_info_t ip_info = {};
    ip4addr_aton(cfg->static_ip, (ip4_addr_t *)&ip_info.ip);
    ip4addr_aton(cfg->static_gw, (ip4_addr_t *)&ip_info.gw);
    ip4addr_aton(cfg->static_nm, (ip4_addr_t *)&ip_info.netmask);

    esp_netif_dhcpc_stop(netif);
    if (esp_netif_set_ip_info(netif, &ip_info) != ESP_OK)
    {
        ESP_LOGW(TAG, "Could not apply static IP; using DHCP");
        esp_netif_dhcpc_start(netif);
        return;
    }

    // DNS: the saved server, or the gateway (most home routers answer DNS).
    esp_netif_dns_info_t dns = {};
    dns.ip.type = ESP_IPADDR_TYPE_V4;
    if (cfg->static_dns[0] == '\0' || !ip4addr_aton(cfg->static_dns, (ip4_addr_t *)&dns.ip.u_addr.ip4))
        dns.ip.u_addr.ip4 = ip_info.gw;
    esp_netif_set_dns_info(netif, ESP_NETIF_DNS_MAIN, &dns);
    ESP_LOGI(TAG, "Using static IP %s", cfg->static_ip);
}

// =========================================================================
// URL / JSON Escaping Helpers for the Setup Page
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
// Captive-portal DNS: answers every query with 192.168.4.1 so phones show the
// setup page automatically after joining the setup network.
// =========================================================================
static void dns_portal_task(void *arg)
{
    (void)arg;
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock < 0)
    {
        ESP_LOGW(TAG, "Captive DNS socket creation failed");
        s_dns_task_hdl = NULL;
        vTaskDelete(NULL);
        return;
    }

    // Short receive timeout so the task notices a stop request promptly.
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
        if (len < 12 || (buf[2] & 0x80))
            continue; // Too short, or a response rather than a query

        // Locate end of QNAME + QTYPE(2) + QCLASS(2)
        int idx = 12;
        while (idx < len && buf[idx] != 0)
            idx += buf[idx] + 1;
        idx += 5;
        if (idx > len || idx + 16 > (int)sizeof(buf))
            continue;

        // Standard response: QR=1, AA=1, RCODE=0, QDCOUNT=1, ANCOUNT=1
        buf[2] = 0x81;
        buf[3] = 0x80;
        buf[6] = 0x00;
        buf[7] = 0x01;
        buf[8] = 0x00;
        buf[9] = 0x00;
        buf[10] = 0x00;
        buf[11] = 0x00;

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
    s_dns_task_hdl = NULL;
    vTaskDelete(NULL);
}

// =========================================================================
// Setup Page (HTML + JSON API)
// =========================================================================
// Every setting of the wand is editable here (menuconfig only sets defaults).
// Fields show the value saved on this wand, or are empty with the default as a
// grey placeholder; clearing a field returns it to the default. Passwords are
// never sent to the page: blank keeps the saved one.
static const char PORTAL_HTML[] =
    "<!DOCTYPE html><html><head><meta charset='utf-8'>"
    "<meta name='viewport' content='width=device-width,initial-scale=1'>"
    "<title>MagicWand Setup</title>"
    "<style>"
    "body{font-family:system-ui,-apple-system,sans-serif;background:#0f172a;color:#e2e8f0;margin:0;padding:16px}"
    ".card{max-width:460px;margin:0 auto;background:#1e293b;border-radius:12px;padding:20px;box-shadow:0 8px 24px rgba(0,0,0,.4)}"
    "h1{margin:0 0 6px;font-size:1.35rem;color:#38bdf8}"
    "p.sub{margin:4px 0 10px;font-size:.85rem;color:#94a3b8}"
    "label{display:block;font-size:.85rem;margin:10px 0 4px;color:#cbd5e1}"
    "input,select{width:100%;box-sizing:border-box;padding:10px;border-radius:8px;border:1px solid #334155;background:#0f172a;color:#f8fafc;font-size:.95rem}"
    "input::placeholder{color:#64748b}"
    "button{cursor:pointer;border:0;border-radius:8px;padding:10px 14px;font-size:.95rem;font-weight:600}"
    ".btn-primary{background:#0284c7;color:#fff;width:100%;margin-top:16px}"
    ".btn-scan{background:#334155;color:#e2e8f0;width:100%;margin-bottom:10px}"
    ".net{display:flex;justify-content:space-between;align-items:center;padding:9px 10px;border-radius:8px;background:#0f172a;margin-bottom:6px;cursor:pointer;border:1px solid #334155}"
    ".net:hover{border-color:#38bdf8}"
    ".meta{font-size:.8rem;color:#94a3b8}"
    "details{margin-top:14px;border-top:1px solid #334155;padding-top:10px}"
    "summary{cursor:pointer;color:#cbd5e1;font-size:.95rem;font-weight:600}"
    "#msg{margin-top:12px;padding:10px;border-radius:8px;display:none;font-size:.9rem}"
    ".ok{background:#064e3b;color:#a7f3d0}.err{background:#7f1d1d;color:#fecaca}"
    "</style></head><body><div class='card'>"
    "<h1>MagicWand Setup</h1>"
    "<p class='sub'>Empty fields use the default shown in grey. Saving restarts the wand.</p>"
    "<button type='button' class='btn-scan' id='scanBtn' onclick='scan()'>Scan Wi-Fi Networks</button>"
    "<div id='nets'></div>"
    "<form id='cfgForm' method='POST' action='/save'>"
    "<label>Wi-Fi network (2.4 GHz)</label><input name='wifi_ssid' maxlength='32'>"
    "<label>Wi-Fi password</label><input name='wifi_pass' type='password' maxlength='63'>"
    "<p class='sub'>Blank keeps the saved password. With a new network name, blank means an open network.</p>"
    "<label>Hostname (shown in your router's device list)</label><input name='hostname' maxlength='32'>"

    "<details><summary>Home Assistant (MQTT)</summary>"
    "<label>Device name</label><input name='dev_name' maxlength='32'>"
    "<label>Device ID (a-z, 0-9, _ and -; unique per wand)</label><input name='dev_id' maxlength='32'>"
    "<label>MQTT broker URI</label><input name='mqtt_uri' maxlength='127'>"
    "<label>MQTT username</label><input name='mqtt_user' maxlength='63'>"
    "<label>MQTT password</label><input name='mqtt_pass' type='password' maxlength='63'>"
    "</details>"

    "<details><summary>Setup portal</summary>"
    "<label>Portal password (8-63 characters)</label><input name='portal_pass' type='password' maxlength='63'>"
    "<p class='sub'>Use the new password to join MagicWand-Setup next time.</p>"
    "<label>Close after idle (minutes)</label><input name='portal_to' type='number'>"
    "<label>Web access from the home network on USB power</label><select name='web_usb'><option value=''></option><option value='1'>On</option><option value='0'>Off</option></select>"
    "<p class='sub'>When on, this page is at http://&lt;wand IP&gt;/ while the wand is plugged in, behind the portal password.</p>"
    "</details>"

    "<details><summary>Advanced Wi-Fi</summary>"
    "<p class='sub'>Static IP: leave empty for DHCP (recommended, with a DHCP reservation on your router).</p>"
    "<label>Static IPv4</label><input name='static_ip'>"
    "<label>Gateway</label><input name='static_gw'>"
    "<label>Netmask</label><input name='static_nm'>"
    "<label>DNS (gateway if empty)</label><input name='static_dns'>"
    "<label>Roam when signal below (dBm)</label><input name='roam_rssi' type='number'>"
    "<label>Roam only to an AP this much stronger (dB)</label><input name='roam_hyst' type='number'>"
    "<label>DHCP timeout (s)</label><input name='ip_to' type='number'>"
    "<label>Maximum retry delay (s)</label><input name='backoff' type='number'>"
    "<label>Reboot as last repair step</label><select name='allow_rbt'><option value=''></option><option value='1'>On</option><option value='0'>Off</option></select>"
    "</details>"

    "<details><summary>Wand</summary>"
    "<label>Prompt for IMU calibration until done</label><select name='cal_prompt'><option value=''></option><option value='1'>On</option><option value='0'>Off</option></select>"
    "<label>Training capture server</label><input name='cap_host' maxlength='63'>"
    "<label>Training capture port</label><input name='cap_port' type='number'>"
#if CONFIG_WAND_COLLECTOR
    "<label>Data collection server (wss://host/wand; empty = off)</label><input name='col_url' maxlength='127'>"
    "<label>Data collection wand token</label><input name='col_token' type='password' maxlength='80'>"
#endif
    "</details>"

    "<button type='submit' class='btn-primary'>Save &amp; Restart</button>"
    "</form><div id='msg'></div>"

    "<details><summary>Firmware</summary>"
    "<p class='sub' id='fw'></p>"
    "<input type='file' id='fwFile' accept='.bin'>"
    "<button type='button' class='btn-primary' onclick='upload()'>Upload &amp; Install</button>"
    "<p class='sub'>Choose build/magic_wand.bin. Only firmware built for this wand and signed with your key is accepted; "
    "if it can't get back online within 2 minutes, the wand returns to the current version.</p>"
    "<div id='fwmsg' class='sub'></div>"
    "</details></div>"
    "<script>"
    "function esc(s){return s.replace(/[&<>\"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','\"':'&quot;',\"'\":'&#39;'}[c]));}"
    "const F=document.getElementById('cfgForm');"
    "async function loadCfg(){try{const r=await fetch('/config');const c=await r.json();"
    "for(const k in c){const el=F.elements[k];if(!el)continue;const f=c[k];"
    "if('set' in f){el.placeholder=f.set?'Saved (leave blank to keep)':'Not set';continue;}"
    "if(el.tagName==='SELECT'){el.options[0].text='Default ('+(f.d==='1'?'on':'off')+')';el.value=f.v;continue;}"
    "el.value=f.v;el.placeholder=f.d?'Default: '+f.d:'';"
    "if('min' in f){el.min=f.min;el.max=f.max;}}}catch(e){}}"
    "async function scan(){const b=document.getElementById('scanBtn'),d=document.getElementById('nets');"
    "b.disabled=true;b.textContent='Scanning...';d.innerHTML='';"
    "try{const r=await fetch('/scan');const list=await r.json();"
    "if(!list.length){d.innerHTML='<p class=sub>No 2.4 GHz networks found.</p>';}else{"
    "list.forEach(n=>{const el=document.createElement('div');el.className='net';"
    "el.innerHTML='<span>'+esc(n.ssid)+'</span><span class=meta>'+n.rssi+' dBm &middot; '+esc(n.auth)+'</span>';"
    "el.onclick=()=>{F.elements.wifi_ssid.value=n.ssid;F.elements.wifi_pass.focus();};"
    "d.appendChild(el);});}}catch(e){d.innerHTML='<p class=sub>Scan failed. Try again.</p>';}"
    "b.disabled=false;b.textContent='Rescan Wi-Fi Networks';}"
    "F.onsubmit=async e=>{e.preventDefault();const m=document.getElementById('msg');"
    "m.style.display='block';m.className='ok';m.textContent='Saving...';"
    "const body=new URLSearchParams(new FormData(F)).toString();"
    "try{const r=await fetch('/save',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body});"
    "const t=await r.text();m.className=r.ok?'ok':'err';m.textContent=t;}catch(err){m.className='ok';m.textContent='Saved! The wand is restarting...';}};"
    "async function loadFw(){try{const v=await(await fetch('/version')).json();"
    "document.getElementById('fw').textContent='Running '+v.version+(v.confirmed?'':' (confirming...)')"
    "+(v.rolled_back?'. '+v.rolled_back+' failed and was rolled back.':'');}catch(e){}}"
    "function upload(){const f=document.getElementById('fwFile').files[0],m=document.getElementById('fwmsg');"
    "if(!f){m.textContent='Choose a firmware file first.';return;}"
    "const x=new XMLHttpRequest();x.open('POST','/update');"
    "x.upload.onprogress=e=>{if(e.lengthComputable)m.textContent='Uploading '+Math.round(e.loaded*100/e.total)+'%';};"
    "x.upload.onload=()=>{m.textContent='Checking and installing...';};"
    "x.onload=()=>{m.textContent=x.responseText;if(x.status==200)setTimeout(()=>location.reload(),20000);};"
    "x.onerror=()=>{m.textContent='Upload failed: connection lost.';};x.send(f);}"
    "loadCfg();scan();loadFw();"
    "</script></body></html>";

// True if the request came in over the setup network (the SoftAP). Joining it
// already took the portal password, so no second password is asked there.
static bool via_setup_network(httpd_req_t *req)
{
    struct sockaddr_in local = {};
    socklen_t len = sizeof(local);
    if (getsockname(httpd_req_to_sockfd(req), (struct sockaddr *)&local, &len) != 0 || local.sin_family != AF_INET)
        return false;
    esp_netif_ip_info_t ap = {};
    return s_ap_netif && esp_netif_get_ip_info(s_ap_netif, &ap) == ESP_OK && local.sin_addr.s_addr == ap.ip.addr;
}

// Every page on the home network needs the portal password (HTTP Basic auth:
// the browser asks once, tools send it with -u). Replies 401 and returns false
// otherwise.
static bool authorized(httpd_req_t *req)
{
    if (via_setup_network(req))
        return true;
    char hdr[200];
    if (httpd_req_get_hdr_value_str(req, "Authorization", hdr, sizeof(hdr)) != ESP_OK)
        hdr[0] = '\0';
    if (sr_basic_auth_matches(hdr, wand_settings_get()->portal_pass))
        return true;
    httpd_resp_set_status(req, "401 Unauthorized");
    httpd_resp_set_hdr(req, "WWW-Authenticate", "Basic realm=\"MagicWand\"");
    httpd_resp_set_type(req, "text/plain");
    httpd_resp_sendstr(req, "Password required: the wand's setup-portal password (any user name)\n");
    return false;
}

static esp_err_t http_root_handler(httpd_req_t *req)
{
    if (!authorized(req))
        return ESP_OK;
    wifi_supervisor_portal_activity();
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, PORTAL_HTML, HTTPD_RESP_USE_STRLEN);
}

// Current settings for the form (passwords are never sent back).
static esp_err_t http_config_handler(httpd_req_t *req)
{
    if (!authorized(req))
        return ESP_OK;
    wifi_supervisor_portal_activity();
    const size_t cap = 4096;
    char *resp = (char *)malloc(cap);
    if (!resp)
        return httpd_resp_send_500(req);
    size_t n = wand_settings_form_json(resp, cap);
    if (n == 0)
    {
        free(resp);
        return httpd_resp_send_500(req);
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t err = httpd_resp_send(req, resp, (ssize_t)n);
    free(resp);
    return err;
}

// Nearby networks for the picker. Scans without dropping the wand's current
// connection (the portal may have been opened from Home Assistant while online).
static esp_err_t http_scan_handler(httpd_req_t *req)
{
    if (!authorized(req))
        return ESP_OK;
    wifi_supervisor_portal_activity();
    wifi_scan_config_t scan_cfg = {};
    scan_cfg.show_hidden = false;
    scan_cfg.scan_type = WIFI_SCAN_TYPE_ACTIVE;

    // The station may be mid-attempt; the driver refuses scans then, so retry briefly.
    esp_err_t err = ESP_FAIL;
    for (int i = 0; i < 4 && err != ESP_OK; i++)
    {
        err = esp_wifi_scan_start(&scan_cfg, true);
        if (err != ESP_OK)
            vTaskDelay(pdMS_TO_TICKS(750));
    }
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

        // One row per network name (records are sorted strongest first)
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
    (void)arg;
    esp_restart();
}

static bool form_lookup(const char *key, char *out, size_t out_len, void *ctx)
{
    return form_get_field((const char *)ctx, key, out, out_len);
}

// Validates and saves the form, then reboots so every module starts cleanly on
// the new settings (they are read once at boot).
static esp_err_t http_save_handler(httpd_req_t *req)
{
    if (!authorized(req))
        return ESP_OK;
    wifi_supervisor_portal_activity();
    if (req->content_len <= 0 || req->content_len > MAX_FORM_BYTES)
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

    char err_msg[160];
    bool network_changed = false;
    esp_err_t err = wand_settings_save_form(form_lookup, body, err_msg, sizeof(err_msg), &network_changed);
    free(body);

    if (err != ESP_OK)
    {
        httpd_resp_send_err(req, err == ESP_ERR_INVALID_ARG ? HTTPD_400_BAD_REQUEST : HTTPD_500_INTERNAL_SERVER_ERROR,
                            err_msg[0] ? err_msg : "Saving settings failed");
        return ESP_OK;
    }

    // Cached APs belong to the old network.
    if (network_changed)
        wifi_supervisor_forget_aps();

    ESP_LOGI(TAG, "Settings saved; rebooting in 1.2 s");
    httpd_resp_set_type(req, "text/plain");
    httpd_resp_sendstr(req, "Settings saved! MagicWand is restarting...");

    // Delay the reboot so the response reaches the phone.
    esp_timer_handle_t restart_timer = NULL;
    esp_timer_create_args_t targs = {};
    targs.callback = delayed_restart_cb;
    targs.name = "portal_reboot";
    if (esp_timer_create(&targs, &restart_timer) == ESP_OK)
        esp_timer_start_once(restart_timer, 1200000ULL);

    return ESP_OK;
}

// POST /update: the body is build/magic_wand.bin; installs it and restarts.
static esp_err_t http_update_handler(httpd_req_t *req)
{
    if (!authorized(req))
        return ESP_OK;
    wifi_supervisor_portal_activity();
    return ota_update_handle_upload(req);
}

// GET /version: what's running (for the page and tools/upload_firmware.ps1).
static esp_err_t http_version_handler(httpd_req_t *req)
{
    if (!authorized(req))
        return ESP_OK;
    char json[192];
    size_t n = ota_update_version_json(json, sizeof(json));
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, json, (ssize_t)n);
}

// Unknown URLs: phones on the setup network probe for captive portals, so they
// are sent to the setup page; on the home network it's a plain 404.
static esp_err_t http_not_found_handler(httpd_req_t *req, httpd_err_code_t err)
{
    (void)err;
    if (!via_setup_network(req))
    {
        httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "Not found");
        return ESP_OK;
    }
    wifi_supervisor_portal_activity();
    httpd_resp_set_status(req, "302 Temporary Redirect");
    httpd_resp_set_hdr(req, "Location", "http://192.168.4.1/");
    return httpd_resp_send(req, "Redirecting to MagicWand Setup", HTTPD_RESP_USE_STRLEN);
}

// =========================================================================
// Web server on/off
// =========================================================================
// Starts or stops the server to match s_web_portal / s_web_lan. Called with
// s_web_lock held.
static void web_apply_locked(void)
{
    bool want = s_web_portal || s_web_lan;
    if (want && !s_httpd)
    {
        httpd_config_t hcfg = HTTPD_DEFAULT_CONFIG();
        hcfg.stack_size = 6144;
        hcfg.max_uri_handlers = 8;
        hcfg.lru_purge_enable = true;
        hcfg.recv_wait_timeout = 10; // Firmware uploads stream for ~15 s

        if (httpd_start(&s_httpd, &hcfg) != ESP_OK)
        {
            s_httpd = NULL;
            ESP_LOGE(TAG, "Failed to start web server");
            return;
        }
        const httpd_uri_t uris[] = {
            {.uri = "/", .method = HTTP_GET, .handler = http_root_handler, .user_ctx = NULL},
            {.uri = "/scan", .method = HTTP_GET, .handler = http_scan_handler, .user_ctx = NULL},
            {.uri = "/config", .method = HTTP_GET, .handler = http_config_handler, .user_ctx = NULL},
            {.uri = "/save", .method = HTTP_POST, .handler = http_save_handler, .user_ctx = NULL},
            {.uri = "/update", .method = HTTP_POST, .handler = http_update_handler, .user_ctx = NULL},
            {.uri = "/version", .method = HTTP_GET, .handler = http_version_handler, .user_ctx = NULL},
        };
        for (const httpd_uri_t &u : uris)
            httpd_register_uri_handler(s_httpd, &u);
        httpd_register_err_handler(s_httpd, HTTPD_404_NOT_FOUND, http_not_found_handler);
        ESP_LOGI(TAG, "Web server on (%s%s%s)", s_web_portal ? "setup portal" : "",
                 s_web_portal && s_web_lan ? ", " : "", s_web_lan ? "home network, USB power" : "");
    }
    else if (!want && s_httpd && !ota_update_blocks_sleep())
    {
        httpd_stop(s_httpd);
        s_httpd = NULL;
        ESP_LOGI(TAG, "Web server off");
    }
}

static void web_set(bool *flag, bool value)
{
    xSemaphoreTake(s_web_lock, portMAX_DELAY);
    *flag = value;
    web_apply_locked();
    xSemaphoreGive(s_web_lock);
}

// Wanted on the home network: on USB power, online, and allowed by the setting.
static bool web_lan_wanted(void)
{
    return wp_web_on_lan(wand_settings_get()->web_on_usb, battery_fg_is_vbus_present(), wifi_supervisor_is_connected());
}

// Follows USB power and the connection. USB power has no event, so it is
// polled: every 5 s on USB (the CPU doesn't light-sleep then anyway), every
// 60 s on battery. While offline it waits on the connection event instead.
static void web_ctl_task(void *arg)
{
    (void)arg;
    for (;;)
    {
        usb_log_update(); // Same USB-power poll: logging follows plug/unplug
        web_set(&s_web_lan, web_lan_wanted());
        TickType_t poll = pdMS_TO_TICKS(battery_fg_is_vbus_present() ? 5000 : 60000);
        if (!wifi_supervisor_is_connected())
            wifi_supervisor_wait_connected(poll);
        else
            vTaskDelay(poll);
    }
}

// =========================================================================
// Portal services (switched on/off by the supervisor)
// =========================================================================
static void portal_services_start(void)
{
    web_set(&s_web_portal, true);
    if (!s_dns_task_hdl)
    {
        s_dns_running = true;
        xTaskCreatePinnedToCore(dns_portal_task, "portal_dns", 3072, NULL, 3, &s_dns_task_hdl, 0);
    }
}

static void portal_services_stop(void)
{
    s_dns_running = false;
    web_set(&s_web_portal, false);
    // Wait for the DNS task to release port 53 so a re-open can bind it again.
    for (int i = 0; i < 20 && s_dns_task_hdl; i++)
        vTaskDelay(pdMS_TO_TICKS(50));
}

// =========================================================================
// Public API
// =========================================================================
esp_err_t wifi_mgr_init(bool force_portal)
{
    if (s_initialized)
        return ESP_OK;

    // Normally done by wand_stats_init(); harmless if already initialized.
    esp_err_t err = nvs_flash_init();
    if (err != ESP_OK)
        return err;

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    s_web_lock = xSemaphoreCreateMutex();
    configASSERT(s_web_lock != NULL);
    s_sta_netif = esp_netif_create_default_wifi_sta();
    s_ap_netif = esp_netif_create_default_wifi_ap();
    apply_optional_static_ip(s_sta_netif);

    const wand_settings_t *cfg = wand_settings_get();
    // Set before the radio starts so the first DHCP request already carries it;
    // otherwise the router lists the wand as "espressif".
    if (esp_netif_set_hostname(s_sta_netif, cfg->hostname) != ESP_OK)
        ESP_LOGW(TAG, "Setting hostname '%s' failed", cfg->hostname);
    const wifi_supervisor_portal_ops_t ops = {
        .start_services = portal_services_start,
        .stop_services = portal_services_stop,
    };
    err = wifi_supervisor_start(cfg->wifi_ssid, cfg->wifi_pass, force_portal, s_sta_netif, s_ap_netif, &ops);
    if (err == ESP_OK)
    {
        s_initialized = true;
        xTaskCreatePinnedToCore(web_ctl_task, "web_ctl", 3072, NULL, 2, NULL, 0);
    }
    return err;
}

bool wifi_mgr_web_keeps_awake(void)
{
    return wp_web_keeps_awake(wand_settings_get()->web_on_usb, battery_fg_is_vbus_present());
}

bool wifi_mgr_wait_connected(TickType_t timeout_ticks) { return wifi_supervisor_wait_connected(timeout_ticks); }
bool wifi_mgr_is_connected(void)                       { return wifi_supervisor_is_connected(); }
bool wifi_mgr_is_portal_active(void)                   { return wifi_supervisor_is_portal_active(); }
int wifi_mgr_get_rssi(void)                            { return wifi_supervisor_get_rssi(); }
void wifi_mgr_prepare_deep_sleep(void)                 { wifi_supervisor_stop_for_sleep(); }
void wifi_mgr_notify_pickup(void)                      { wifi_supervisor_notify_pickup(); }
static volatile bool s_app_busy = false;
void wifi_mgr_set_app_busy(bool busy)
{
    s_app_busy = busy;
    wifi_supervisor_set_app_busy(busy);
}
bool wifi_mgr_is_app_busy(void) { return s_app_busy; }
void wifi_mgr_request_portal(void)                     { wifi_supervisor_request_portal(); }
void wifi_mgr_get_stats(wifi_mgr_stats_t *out)         { wifi_supervisor_get_stats(out); }
void wifi_mgr_set_change_callback(void (*cb)(void))    { wifi_supervisor_set_change_callback(cb); }
