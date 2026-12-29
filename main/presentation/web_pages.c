// web_pages.c - HTML page handlers for the embedded web server.
#include <string.h>
#include <inttypes.h>
#include <stdbool.h>
#include <math.h>
#include "esp_log.h"
#include "esp_netif.h"
#include "lwip/inet.h"
#include "esp_http_server.h"
#include "temp_reg.h"
#include "config_store.h"
#include "wifi.h"
#include "web_pages.h"

// Tag for logs
static const char *TAG = "ESP32C6-AP-HTTP";

// Buffer sizes for page building (moved from http_serv.c).
#define HTTP_ROW_BUFFER_SIZE       512
#define HTTP_STATUS_BUFFER_SIZE    256
#define HTTP_PID_INPUT_BUFFER_SIZE 512
#define HTTP_IP_BUFFER_SIZE        64

// Macro for sending chunks with automatic length; a failed send (client
// went away) is logged instead of being silently reported as success.
#define SEND_CHUNK(req, str)                                                                       \
    do                                                                                             \
    {                                                                                              \
        esp_err_t _chunk_err = httpd_resp_send_chunk((req), (str), strlen(str));                   \
        if (_chunk_err != ESP_OK)                                                                  \
        {                                                                                          \
            ESP_LOGW(TAG, "send chunk failed: %s", esp_err_to_name(_chunk_err));                   \
        }                                                                                          \
    } while (0)

// Home page handler (/) - Status and controls without chart
esp_err_t web_page_home_get(httpd_req_t *req)
{
    ESP_LOGI(TAG, "=== HOME page requested ===");
    char ip_str[16];
    esp_netif_ip_info_t ip_info;

    esp_netif_t *netif = wifi_netif();
    if (netif == NULL)
    {
        ESP_LOGE(TAG, "Failed to get Wi-Fi interface");
        strcpy(ip_str, "0.0.0.0");
    }
    else
    {
        esp_netif_get_ip_info(netif, &ip_info);
        inet_ntoa_r(ip_info.ip.addr, ip_str, sizeof(ip_str));
    }

    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache, no-store, must-revalidate");
    httpd_resp_set_hdr(req, "Pragma", "no-cache");
    httpd_resp_set_hdr(req, "Expires", "0");

    // clang-format off

    // Send beginning of HTML
    SEND_CHUNK(req, "<!DOCTYPE html><html>\n");
    SEND_CHUNK(req, "<head><meta charset=\"UTF-8\">\n");
    SEND_CHUNK(req, "<meta name=\"viewport\" content=\"width=device-width, initial-scale=1.0, maximum-scale=5.0, user-scalable=yes\">\n");
    SEND_CHUNK(req, "<title>Temperature Regulator</title>\n");
    SEND_CHUNK(req, "<style>\n");
    SEND_CHUNK(req, "* { margin: 0; padding: 0; box-sizing: border-box; }\n");
    SEND_CHUNK(req, "body { font-family: -apple-system, BlinkMacSystemFont, Arial, sans-serif; background: linear-gradient(135deg, #FFF3E2 0%, #E2B07A 100%); min-height: 100vh; color: #22223B; padding: 20px; }\n");
    SEND_CHUNK(req, ".container { max-width: 800px; margin: 0 auto; }\n");
    SEND_CHUNK(req, ".header { text-align: center; margin-bottom: 20px; }\n");
    SEND_CHUNK(req, "h1 { font-size: 2rem; font-weight: 400; margin-bottom: 5px; color: #FF6F3C; text-shadow: 0 2px 4px rgba(255,111,60,0.15); }\n");
    SEND_CHUNK(req, ".card { background: rgba(255, 243, 226, 0.98); backdrop-filter: blur(10px); border-radius: 16px; padding: 24px; box-shadow: 0 8px 32px rgba(255, 111, 60, 0.08); border: 1px solid #FFD166; margin-bottom: 20px; overflow: hidden; }\n");
    SEND_CHUNK(req, ".status-grid { display: grid; grid-template-columns: 1fr 1fr; gap: 15px; margin: 20px 0; }\n");
    SEND_CHUNK(req, ".status-item { background: #FFF3E2; border-radius: 12px; padding: 16px; text-align: center; border: 2px solid transparent; transition: all 0.3s ease; }\n");
    SEND_CHUNK(req, ".status-item:hover { border-color: #FF6F3C; transform: translateY(-2px); }\n");
    SEND_CHUNK(req, ".status-value { font-size: 1.8rem; font-weight: 600; margin-bottom: 5px; color: #D7263D; }\n");
    SEND_CHUNK(req, ".status-label { font-size: 0.9rem; color: #E2725B; text-transform: uppercase; letter-spacing: 0.5px; }\n");
    SEND_CHUNK(req, ".screen-display { background: #22223B; color: #FFD166; font-family: 'Courier New', Courier, monospace; padding: 15px; border-radius: 8px; font-size: 1.5rem; text-align: center; border: 2px solid #FF6F3C; display: inline-block; min-width: 120px; font-weight: bold; }\n");
    SEND_CHUNK(req, ".controls { text-align: center; margin: 20px 0; }\n");
    SEND_CHUNK(req, ".button { padding: 12px 24px; margin: 5px; border: none; border-radius: 25px; font-size: 1rem; font-weight: 500; cursor: pointer; transition: all 0.3s ease; text-transform: uppercase; letter-spacing: 0.5px; text-decoration: none; display: inline-block; }\n");
    SEND_CHUNK(req, ".btn-primary { background: linear-gradient(45deg, #FF6F3C, #FFD166); color: #22223B; }\n");
    SEND_CHUNK(req, ".btn-danger { background: linear-gradient(45deg, #D7263D, #FF6F3C); color: #FFF3E2; }\n");
    SEND_CHUNK(req, ".btn-secondary { background: linear-gradient(45deg, #E2B07A, #E2725B); color: #22223B; }\n");
    SEND_CHUNK(req, ".button:hover { transform: translateY(-2px); box-shadow: 0 4px 12px rgba(0,0,0,0.2); }\n");
    SEND_CHUNK(req, ".info-text { text-align: center; margin-top: 20px; color: #E2725B; font-size: 0.9rem; }\n");
    SEND_CHUNK(req, "@media (max-width: 768px) { \n");
    SEND_CHUNK(req, "  .status-grid { grid-template-columns: 1fr 1fr; } \n");
    SEND_CHUNK(req, "  h1 { font-size: 1.5rem; } \n");
    SEND_CHUNK(req, "  .card { padding: 16px; margin-bottom: 15px; } \n");
    SEND_CHUNK(req, "  .button { padding: 10px 20px; font-size: 0.9rem; min-width: 100px; } \n");
    SEND_CHUNK(req, "  .screen-display { font-size: 1.3rem; padding: 12px; min-width: 100px; } \n");
    SEND_CHUNK(req, "  .status-label { font-size: 0.75rem; } \n");
    SEND_CHUNK(req, "  body { padding: 10px; } \n");
    SEND_CHUNK(req, "  .header { margin-bottom: 15px; } \n");
    SEND_CHUNK(req, "}\n");
    SEND_CHUNK(req, "</style>\n");
    SEND_CHUNK(req, "</head>\n");
    SEND_CHUNK(req, "<body>\n");
    SEND_CHUNK(req, "<div class=\"container\">\n");
    SEND_CHUNK(req, "<div class=\"header\"><h1>&#128293; Temperature Regulator</h1></div>\n");

    // Get current values from one regulation snapshot (no torn reads
    // across a start/stop/fault transition while rendering the page).
    regulation_status_snapshot_t rsnap;
    if (!regulation_get_status_snapshot(&rsnap))
    {
        memset(&rsnap, 0, sizeof(rsnap));
        rsnap.measured_c = NAN;
        rsnap.target_c = NAN;
    }
    uint32_t elapsed_sec = rsnap.elapsed_sec;
    uint32_t el_min = elapsed_sec / 60;
    uint32_t el_sec = elapsed_sec % 60;
    uint32_t remaining_sec = rsnap.remaining_sec;
    uint32_t rem_min = remaining_sec / 60;
    uint32_t rem_sec = remaining_sec % 60;
    float set_temp = rsnap.target_c;
    float measured_temp = rsnap.measured_c;

    // Send status card
    SEND_CHUNK(req, "<div class=\"card\">\n");
    SEND_CHUNK(req, "<h2 style=\"text-align: center; color: #FF6F3C; margin-bottom: 20px;\">&#128200; System Status</h2>\n");
    SEND_CHUNK(req, "<div class=\"status-grid\">\n");
    
    // Current Temperature
    char status[HTTP_STATUS_BUFFER_SIZE];
    SEND_CHUNK(req, "<div class=\"status-item\">\n");
    if (isnan(measured_temp))
    {
        snprintf(status, sizeof(status), "<div class=\"screen-display\">--.-°C</div>\n");
    }
    else
    {
        snprintf(status, sizeof(status), "<div class=\"screen-display\">%.1f°C</div>\n", (double)measured_temp);
    }
    SEND_CHUNK(req, status);
    SEND_CHUNK(req, "<div class=\"status-label\">Measured Temp</div>\n");
    SEND_CHUNK(req, "</div>\n");
    
    // Target Temperature
    SEND_CHUNK(req, "<div class=\"status-item\">\n");
    snprintf(status, sizeof(status), "<div class=\"screen-display\">%.1f°C</div>\n", set_temp);
    SEND_CHUNK(req, status);
    SEND_CHUNK(req, "<div class=\"status-label\">Set Temp</div>\n");
    SEND_CHUNK(req, "</div>\n");
    
    // Elapsed Time
    SEND_CHUNK(req, "<div class=\"status-item\">\n");
    snprintf(status, sizeof(status), "<div class=\"status-value\">%02" PRIu32 ":%02" PRIu32 "</div>\n", el_min, el_sec);
    SEND_CHUNK(req, status);
    SEND_CHUNK(req, "<div class=\"status-label\">Elapsed Time</div>\n");
    SEND_CHUNK(req, "</div>\n");
    
    // Remaining Time
    SEND_CHUNK(req, "<div class=\"status-item\">\n");
    snprintf(status, sizeof(status), "<div class=\"status-value\">%02" PRIu32 ":%02" PRIu32 "</div>\n", rem_min, rem_sec);
    SEND_CHUNK(req, status);
    SEND_CHUNK(req, "<div class=\"status-label\">Time Remaining</div>\n");
    SEND_CHUNK(req, "</div>\n");
    
    SEND_CHUNK(req, "</div>\n");  // end status-grid
    SEND_CHUNK(req, "</div>\n");  // end card

    // Control Buttons (home page)
    SEND_CHUNK(req, "<div class=\"controls\">\n");
    // Start/Stop are POST forms: state changes must not be GETs (prefetch-safe).
    SEND_CHUNK(req, "<form method=\"post\" action=\"/on\" style=\"display:inline\"><button type=\"submit\" class=\"button btn-primary\">&#9654; Start</button></form>\n");
    SEND_CHUNK(req, "<form method=\"post\" action=\"/off\" style=\"display:inline\"><button type=\"submit\" class=\"button btn-danger\">&#9632; Stop</button></form>\n");
    SEND_CHUNK(req, "<a href=\"/config\"><button class=\"button btn-secondary\">&#9881; Config</button></a>\n");
    SEND_CHUNK(req, "<a href=\"/wifi\"><button class=\"button btn-secondary\">Wi-Fi Setup</button></a>\n");
    SEND_CHUNK(req, "</div>\n");

    // On-device Autotune Card
    SEND_CHUNK(req, "<div class=\"card\">\n");
    SEND_CHUNK(req, "<h2 style=\"text-align: center; color: #FF6F3C; margin-bottom: 12px;\">&#9881; Autotune (Relay Feedback)</h2>\n");
    SEND_CHUNK(req, "<div style=\"display:flex;gap:10px;flex-wrap:wrap;justify-content:center;align-items:end;margin-bottom:10px;\">\n");
    SEND_CHUNK(req, "<label style=\"font-size:.85rem;\">Target &deg;C<br><input id=\"at_target\" type=\"number\" value=\"60\" min=\"30\" max=\"150\" style=\"width:72px;padding:6px;\"></label>\n");
    SEND_CHUNK(req, "<label style=\"font-size:.85rem;\">Hyst &plusmn;&deg;C<br><input id=\"at_hyst\" type=\"number\" value=\"1.0\" step=\"0.1\" min=\"0.2\" max=\"10\" style=\"width:72px;padding:6px;\"></label>\n");
    SEND_CHUNK(req, "<label style=\"font-size:.85rem;\">Duty %<br><input id=\"at_duty\" type=\"number\" value=\"50\" min=\"5\" max=\"100\" style=\"width:72px;padding:6px;\"></label>\n");
    SEND_CHUNK(req, "<label style=\"font-size:.85rem;\">Cycles<br><input id=\"at_cycles\" type=\"number\" value=\"4\" min=\"3\" max=\"8\" style=\"width:60px;padding:6px;\"></label>\n");
    SEND_CHUNK(req, "<label style=\"font-size:.85rem;\">Rule<br><select id=\"at_rule\" style=\"padding:6px;\"><option value=\"tyreus-luyben\">Tyreus-Luyben</option><option value=\"no-overshoot\">No-Overshoot</option></select></label>\n");
    SEND_CHUNK(req, "<label style=\"font-size:.85rem;\"><input id=\"at_save\" type=\"checkbox\"> Auto-save NVS</label>\n");
    SEND_CHUNK(req, "</div>\n");
    SEND_CHUNK(req, "<div class=\"controls\" style=\"margin:8px 0;\"><button type=\"button\" id=\"btn_autotune\" onclick=\"startAutotune()\" class=\"button btn-primary\">&#127919; Start Autotune</button></div>\n");
    SEND_CHUNK(req, "<p id=\"at_status\" class=\"info-text\" style=\"margin-top:6px;font-family:monospace;\">Autotune: idle</p>\n");
    SEND_CHUNK(req, "</div>\n");

    // Send IP
    char ip_html[HTTP_IP_BUFFER_SIZE];
    snprintf(ip_html, sizeof(ip_html), "<p class=\"info-text\">IP: %s</p>\n", ip_str);
    SEND_CHUNK(req, ip_html);

    SEND_CHUNK(req, "</div>\n"); // end container

    // Minimal status updater
    SEND_CHUNK(req, "<script>\n");
    SEND_CHUNK(req, "function formatMinutes(mins){ const val=Math.max(0, Math.floor(mins||0)); return val.toString().padStart(2,'0')+':00'; }\n");
    SEND_CHUNK(req, "async function updateStatus(){\n");
    SEND_CHUNK(req, "  try{\n");
    SEND_CHUNK(req, "    const r=await fetch('/status');\n");
    SEND_CHUNK(req, "    const d=await r.json();\n");
    SEND_CHUNK(req, "    const mode=typeof d.mode==='number'?d.mode:1;\n");
    SEND_CHUNK(req, "    const regulating=d.regulating||0;\n");
    SEND_CHUNK(req, "    const els=document.querySelectorAll('.screen-display');\n");
    SEND_CHUNK(req, "    if(els[0]) els[0].innerText=d.measured+'\\u00B0C';\n");
    SEND_CHUNK(req, "    let setText='--\\u00B0C';\n");
    SEND_CHUNK(req, "    if(regulating && typeof d.target==='number'){\n");
    SEND_CHUNK(req, "      setText=d.target.toFixed(1)+'\\u00B0C';\n");
    SEND_CHUNK(req, "    }else if(mode===0){\n");
    SEND_CHUNK(req, "      setText=(d.point_temp??0)+'\\u00B0C';\n");
    SEND_CHUNK(req, "    }else{\n");
    SEND_CHUNK(req, "      const curveTemp=(typeof d.curve_temp==='number' && d.curve_temp!==0)?d.curve_temp:d.target;\n");
    SEND_CHUNK(req, "      if(typeof curveTemp==='number'){ setText=curveTemp+'\\u00B0C'; }\n");
    SEND_CHUNK(req, "    }\n");
    SEND_CHUNK(req, "    if(els[1]) els[1].innerText=setText;\n");
    SEND_CHUNK(req, "    const vals=document.querySelectorAll('.status-value');\n");
    SEND_CHUNK(req, "    if(regulating){\n");
    SEND_CHUNK(req, "      const em=Math.floor(d.elapsed/60), es=d.elapsed%60;\n");
    SEND_CHUNK(req, "      const rm=Math.floor(d.remaining/60), rs=d.remaining%60;\n");
    SEND_CHUNK(req, "      if(vals[0]) vals[0].innerText=em.toString().padStart(2,'0')+':'+es.toString().padStart(2,'0');\n");
    SEND_CHUNK(req, "      if(vals[1]) vals[1].innerText=rm.toString().padStart(2,'0')+':'+rs.toString().padStart(2,'0');\n");
    SEND_CHUNK(req, "    }else{\n");
    SEND_CHUNK(req, "      if(vals[0]) vals[0].innerText='00:00';\n");
    SEND_CHUNK(req, "      if(vals[1]){\n");
    SEND_CHUNK(req, "        if(mode===0){\n");
    SEND_CHUNK(req, "          vals[1].innerText=formatMinutes(d.point_time);\n");
    SEND_CHUNK(req, "        }else{\n");
    SEND_CHUNK(req, "          vals[1].innerText=formatMinutes(d.curve_time);\n");
    SEND_CHUNK(req, "        }\n");
    SEND_CHUNK(req, "      }\n");
    SEND_CHUNK(req, "    }\n");
    SEND_CHUNK(req, "  }catch(e){ }\n");
    SEND_CHUNK(req, "}\n");
    SEND_CHUNK(req, "async function updateAutotune(){\n");
    SEND_CHUNK(req, "  try{\n");
    SEND_CHUNK(req, "    const r=await fetch('/autotune');\n");
    SEND_CHUNK(req, "    const d=await r.json();\n");
    SEND_CHUNK(req, "    const el=document.getElementById('at_status');\n");
    SEND_CHUNK(req, "    if(!el) return;\n");
    SEND_CHUNK(req, "    if(d.state==='running'){ el.innerText='Autotune: RUNNING cycle '+d.cycles_done+'/'+d.target_cycles; }\n");
    SEND_CHUNK(req, "    else if(d.state==='done'){ el.innerText='Autotune DONE: Ku='+d.ku.toFixed(2)+' Pu='+d.pu_sec.toFixed(1)+'s -> Kp='+d.kp.toFixed(4)+' Ki='+d.ki.toFixed(6)+' Kd='+d.kd.toFixed(4); }\n");
    SEND_CHUNK(req, "    else if(d.state==='aborted'){ el.innerText='Autotune ABORTED: '+(d.error||''); }\n");
    SEND_CHUNK(req, "    else{ el.innerText='Autotune: idle'; }\n");
    SEND_CHUNK(req, "  }catch(e){ }\n");
    SEND_CHUNK(req, "}\n");
    SEND_CHUNK(req, "async function startAutotune(){\n");
    SEND_CHUNK(req, "  const body={\n");
    SEND_CHUNK(req, "    target_c: parseFloat(document.getElementById('at_target').value)||60,\n");
    SEND_CHUNK(req, "    hysteresis_c: parseFloat(document.getElementById('at_hyst').value)||1.0,\n");
    SEND_CHUNK(req, "    output_pct: parseInt(document.getElementById('at_duty').value)||50,\n");
    SEND_CHUNK(req, "    target_cycles: parseInt(document.getElementById('at_cycles').value)||4,\n");
    SEND_CHUNK(req, "    rule: document.getElementById('at_rule').value||'tyreus-luyben',\n");
    SEND_CHUNK(req, "    auto_save: !!document.getElementById('at_save').checked\n");
    SEND_CHUNK(req, "  };\n");
    SEND_CHUNK(req, "  try{\n");
    SEND_CHUNK(req, "    const r=await fetch('/autotune',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});\n");
    SEND_CHUNK(req, "    const d=await r.json();\n");
    SEND_CHUNK(req, "    const el=document.getElementById('at_status');\n");
    SEND_CHUNK(req, "    if(d.ok){ if(el) el.innerText='Autotune: starting...'; updateAutotune(); }\n");
    SEND_CHUNK(req, "    else{ if(el) el.innerText='Autotune error: '+(d.error||r.status); }\n");
    SEND_CHUNK(req, "  }catch(e){ const el=document.getElementById('at_status'); if(el) el.innerText='Autotune request failed'; }\n");
    SEND_CHUNK(req, "}\n");
    SEND_CHUNK(req, "window.addEventListener('load', updateStatus);\n");
    SEND_CHUNK(req, "window.addEventListener('load', updateAutotune);\n");
    SEND_CHUNK(req, "setInterval(updateStatus, 1000);\n");
    SEND_CHUNK(req, "setInterval(updateAutotune, 2000);\n");
    SEND_CHUNK(req, "</script>\n");

    SEND_CHUNK(req, "</body></html>\n");

    // clang-format on

    // End Response
    httpd_resp_send_chunk(req, NULL, 0);

    ESP_LOGI(TAG, "=== HOME page sent successfully ===");

    return ESP_OK;
}

esp_err_t web_page_wifi_get(httpd_req_t *req)
{
    wifi_settings_t settings;
    esp_err_t err = wifi_settings_load(&settings);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to read Wi-Fi settings: %s", esp_err_to_name(err));
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Could not read Wi-Fi settings");
        return ESP_FAIL;
    }

    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    SEND_CHUNK(req, "<!doctype html><html><head><meta charset=\"utf-8\">");
    SEND_CHUNK(req, "<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">");
    SEND_CHUNK(req, "<title>Wi-Fi Setup</title><style>");
    SEND_CHUNK(req,
               "body{font-family:Arial,sans-serif;background:#fff3e2;color:#22223b;margin:0;"
               "padding:20px}");
    SEND_CHUNK(req,
               "main{max-width:560px;margin:30px "
               "auto;background:#fff;padding:24px;border-radius:14px;box-shadow:0 4px 16px "
               "rgba(0,0,0,.08)}");
    SEND_CHUNK(req,
               "label{display:block;margin:14px 0 "
               "6px;font-weight:600}input,select{box-sizing:border-box;width:100%;padding:11px;"
               "border:1px solid #d5a96c;border-radius:8px}");
    SEND_CHUNK(req,
               ".check{display:flex;align-items:center;gap:8px;font-weight:400;margin-top:10px}."
               "check input{width:auto}");
    SEND_CHUNK(req,
               "button{margin:16px 8px 0 0;padding:11px "
               "18px;border:0;border-radius:20px;background:#ff9b50;color:#fff;font-size:.95rem;"
               "cursor:pointer}");
    SEND_CHUNK(req,
               ".btn-ap{background:#4a5568}.note{font-size:.9rem;color:#4a5568;background:#fff8ee;"
               "padding:10px 12px;border-radius:8px}");
    SEND_CHUNK(req, "</style></head><body><main><h1>Wi-Fi Setup</h1>");
    char cur_mode[16], cur_ssid[33], cur_ip[16], cur_status[16], status_buf[160];
    wifi_get_display_details(
        cur_mode, sizeof(cur_mode), cur_ssid, sizeof(cur_ssid), cur_ip, sizeof(cur_ip), NULL, 0);
    wifi_get_connection_status(cur_status, sizeof(cur_status));
    snprintf(
        status_buf,
        sizeof(status_buf),
        "<p class=\"note\">Active: <strong>%s</strong> (%s) &middot; IP: <strong>%s</strong></p>",
        cur_mode,
        cur_status,
        cur_ip);
    SEND_CHUNK(req, status_buf);
    if (settings.mode == WIFI_APP_MODE_STA && wifi_is_ap_mode())
    {
        SEND_CHUNK(req,
                   "<p><strong>Router connection is unavailable.</strong> The device fell back to "
                   "its AP; enter the router details below.</p>");
    }
    SEND_CHUNK(
        req, "<p>Passwords are stored in NVS on this device and are never shown on this page.</p>");
    SEND_CHUNK(req, "<label for=\"mode\">Connection mode</label><select id=\"mode\">");
    SEND_CHUNK(req,
               settings.mode == WIFI_APP_MODE_AP
                   ? "<option value=\"AP\" selected>Device access point (AP)</option><option "
                     "value=\"STA\">Join my router Wi-Fi (STA)</option>"
                   : "<option value=\"AP\">Device access point (AP)</option><option value=\"STA\" "
                     "selected>Join my router Wi-Fi (STA)</option>");
    SEND_CHUNK(req, "</select><label for=\"ssid\">Router Wi-Fi name (SSID)</label>");
    SEND_CHUNK(req,
               "<input id=\"ssid\" maxlength=\"32\" autocomplete=\"off\" placeholder=\"Leave blank "
               "to keep saved SSID\">");
    SEND_CHUNK(req, "<label for=\"password\">Router Wi-Fi password</label>");
    SEND_CHUNK(req,
               "<input id=\"password\" type=\"password\" maxlength=\"63\" "
               "autocomplete=\"new-password\" placeholder=\"Leave blank to keep saved password\">");
    SEND_CHUNK(req,
               "<label class=\"check\"><input id=\"clear_password\" type=\"checkbox\">Clear saved "
               "router password (open network)</label>");
    SEND_CHUNK(req, "<label for=\"ap_password\">Device AP password (optional, 8-63 chars)</label>");
    SEND_CHUNK(req,
               "<input id=\"ap_password\" type=\"password\" maxlength=\"63\" "
               "autocomplete=\"new-password\" placeholder=\"Leave blank to keep current/default AP "
               "password\">");
    SEND_CHUNK(req,
               "<p class=\"note\">After saving, the device restarts. You can always return to AP "
               "mode from the OLED menu (<strong>Wi-Fi &rarr; Reset to AP</strong>).</p>");
    SEND_CHUNK(req, "<button onclick=\"saveWifi()\">Save and restart</button>");
    SEND_CHUNK(req, "<button class=\"btn-ap\" onclick=\"resetAp()\">Reset to AP</button>");
    SEND_CHUNK(req, "<a href=\"/\" style=\"margin-left:8px\">Home</a><p id=\"result\"></p>");
    SEND_CHUNK(req,
               "<script>async function postWifi(body){const "
               "result=document.getElementById('result');result.textContent='Saving...';");
    SEND_CHUNK(req,
               "try{const r=await "
               "fetch('/wifi/save',{method:'POST',headers:{'Content-Type':'application/"
               "json'},body:JSON.stringify(body)});");
    SEND_CHUNK(req,
               "const text=await r.text();if(!r.ok)throw new Error(text||'Save failed');const "
               "d=JSON.parse(text);if(!d.ok)throw new Error(d.message||'Save "
               "failed');result.textContent=d.message;");
    SEND_CHUNK(req, "}catch(e){result.textContent=e.message;}}");
    SEND_CHUNK(req,
               "function "
               "saveWifi(){postWifi({mode:document.getElementById('mode').value,ssid:document."
               "getElementById('ssid').value,password:document.getElementById('password').value,"
               "clear_password:document.getElementById('clear_password').checked,ap_password:"
               "document.getElementById('ap_password').value});}");
    SEND_CHUNK(req, "function resetAp(){postWifi({mode:'AP'});}</script></main></body></html>");
    httpd_resp_send_chunk(req, NULL, 0);
    return ESP_OK;
}

// Config page handler (/config)
esp_err_t web_page_config_get(httpd_req_t *req)
{
    char ip_str[16];
    esp_netif_ip_info_t ip_info;

    esp_netif_t *netif = wifi_netif();
    if (netif == NULL)
    {
        ESP_LOGE(TAG, "Failed to get Wi-Fi interface");
        strcpy(ip_str, "0.0.0.0");
    }
    else
    {
        esp_netif_get_ip_info(netif, &ip_info);
        inet_ntoa_r(ip_info.ip.addr, ip_str, sizeof(ip_str));
    }

    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache, no-store, must-revalidate");
    httpd_resp_set_hdr(req, "Pragma", "no-cache");
    httpd_resp_set_hdr(req, "Expires", "0");

    // clang-format off

    // Send beginning of HTML
    SEND_CHUNK(req, "<!DOCTYPE html><html>\n");
    SEND_CHUNK(req, "<head><meta charset=\"UTF-8\">\n");
    SEND_CHUNK(req, "<meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">\n");
    SEND_CHUNK(req, "<title>Configuration - Temp Regulator</title>\n");
    SEND_CHUNK(req, "<style>\n");
    SEND_CHUNK(req, "* { margin: 0; padding: 0; box-sizing: border-box; }\n");
    SEND_CHUNK(req, "body { font-family: -apple-system, BlinkMacSystemFont, Arial, sans-serif; background: linear-gradient(135deg, #FFF3E2 0%, #E2B07A 100%); min-height: 100vh; color: #22223B; padding: 20px; }\n");
    SEND_CHUNK(req, ".container { max-width: 900px; margin: 0 auto; }\n");
    SEND_CHUNK(req, ".header { text-align: center; margin-bottom: 30px; }\n");
    SEND_CHUNK(req, "h1 { font-size: 2.5rem; font-weight: 300; margin-bottom: 10px; color: #FF6F3C; text-shadow: 0 2px 4px rgba(255,111,60,0.15); }\n");
    SEND_CHUNK(req, ".card { background: rgba(255, 243, 226, 0.98); border-radius: 16px; padding: 24px; box-shadow: 0 8px 32px rgba(255, 111, 60, 0.08); border: 1px solid #FFD166; margin-bottom: 20px; }\n");
    SEND_CHUNK(req, "table { margin: 20px auto; border-collapse: collapse; width: 100%; }\n");
    SEND_CHUNK(req, "th, td { border: 1px solid #FFD166; padding: 12px; text-align: center; }\n");
    SEND_CHUNK(req, "th { background-color: #FF6F3C; color: white; font-weight: 500; text-transform: uppercase; letter-spacing: 0.5px; }\n");
    SEND_CHUNK(req, "input[type=number] { width: 80px; padding: 8px; border: 2px solid #FFD166; border-radius: 8px; text-align: center; }\n");
    SEND_CHUNK(req, "input[type=checkbox] { transform: scale(1.3); }\n");
    SEND_CHUNK(req, ".button { padding: 12px 24px; margin: 10px 5px; border: none; border-radius: 25px; font-size: 1rem; font-weight: 500; cursor: pointer; transition: all 0.3s ease; text-transform: uppercase; letter-spacing: 0.5px; }\n");
    SEND_CHUNK(req, ".btn-primary { background: linear-gradient(45deg, #FF6F3C, #FFD166); color: #22223B; }\n");
    SEND_CHUNK(req, ".btn-secondary { background: linear-gradient(45deg, #E2B07A, #E2725B); color: #22223B; }\n");
    SEND_CHUNK(req, ".button:hover { transform: translateY(-2px); box-shadow: 0 4px 12px rgba(0,0,0,0.2); }\n");
    SEND_CHUNK(req, ".param-section { background: #FFF3E2; border-radius: 12px; padding: 16px; margin: 15px 0; }\n");
    SEND_CHUNK(req, ".param-section h3 { color: #FF6F3C; margin-bottom: 10px; }\n");
    SEND_CHUNK(req, ".info-text { text-align: center; color: #E2725B; font-size: 0.9rem; margin: 10px 0; }\n");
    SEND_CHUNK(req, "@media (max-width: 768px) { table { font-size: 0.85rem; } input[type=number] { width: 60px; padding: 5px; } .card { padding: 16px; } }\n");
    SEND_CHUNK(req, "</style>\n");
    SEND_CHUNK(req, "</head>\n");
    SEND_CHUNK(req, "<body>\n");
    SEND_CHUNK(req, "<div class=\"container\">\n");
    SEND_CHUNK(req, "<div class=\"header\"><h1>&#9881; Configuration</h1></div>\n");
    SEND_CHUNK(req, "<div class=\"card\"><a href=\"/wifi\"><button class=\"button btn-secondary\">Wi-Fi Setup</button></a></div>\n");
    SEND_CHUNK(req, "<div class=\"card\">\n");
    SEND_CHUNK(req, "<h2 style=\"text-align: center; color: #FF6F3C; margin-bottom: 15px;\">Temperature Profile</h2>\n");
    SEND_CHUNK(req, "<p class=\"info-text\">Configure up to 10 temperature regulation points</p>\n");
    SEND_CHUNK(req, "<table>\n");
    SEND_CHUNK(req, "<tr><th>Enable</th><th>Time (min)</th><th>Start Temp (°C)</th><th>End Temp (°C)</th></tr>\n");

    // Saved curve profile from config_store RAM. Point-mode activation writes
    // only the ACTIVE profile in temp_reg, so this view is never corrupted.
    regulation_point_t current_points[MAX_POINTS];
    config_store_get_points(current_points);

    // Send table rows
    char row[HTTP_ROW_BUFFER_SIZE];
    char checked_str[10];
    for (uint8_t i = 1; i <= MAX_POINTS; i++) {
        checked_str[0] = '\0';
        if (current_points[i-1].enabled) {
            strcpy(checked_str, "checked");
        }
        snprintf(row, sizeof(row),
                 "<tr><td><input type=\"checkbox\" name=\"enable%d\" %s></td>"
                 "<td><input type=\"number\" name=\"time%d\" min=\"0\" step=\"1\" value=\"%" PRIu32 "\" placeholder=\"min\"></td>"
                 "<td><input type=\"number\" name=\"start_temp%d\" min=\"%d\" max=\"%d\" step=\"1\" value=\"%d\" placeholder=\"&deg;C\"></td>"
                 "<td><input type=\"number\" name=\"end_temp%d\" min=\"%d\" max=\"%d\" step=\"1\" value=\"%d\" placeholder=\"&deg;C\"></td></tr>\n",
                 i,
                 checked_str,
                 i,
                 current_points[i-1].time_min,
                 CFG_TEMP_MIN_C,
                 CFG_TEMP_MAX_C,
                 i,
                 current_points[i-1].start_temp_c,
                 CFG_TEMP_MIN_C,
                 CFG_TEMP_MAX_C,
                 i,
                 current_points[i-1].end_temp_c);
        httpd_resp_send_chunk(req, row, strlen(row));
    }

    // Close table
    SEND_CHUNK(req, "</table>\n");
    SEND_CHUNK(req, "</div>\n");  // end card
    
    // Regulation Mode Card
    uint8_t current_mode = config_store_get_mode();
    SEND_CHUNK(req, "<div class=\"card\">\n");
    SEND_CHUNK(req, "<h2 style=\"text-align: center; color: #FF6F3C; margin-bottom: 15px;\">Regulation Mode</h2>\n");
    SEND_CHUNK(req, "<p class=\"info-text\">Select regulation mode for temperature control</p>\n");
    SEND_CHUNK(req, "<div class=\"param-section\">\n");
    char mode_selector[512];
    snprintf(mode_selector, sizeof(mode_selector),
             "<div style=\"text-align: center; margin: 15px 0;\">"
             "<label style=\"font-size: 1rem; margin-right: 15px; font-weight: 500;\">Select Mode:</label>"
             "<select id=\"mode_select\" style=\"padding: 8px 16px; font-size: 1rem; border: 2px solid #FFD166; border-radius: 8px; background: #FFF3E2; color: #22223B; cursor: pointer;\">"
             "<option value=\"0\"%s>Point (Single Setpoint)</option>"
             "<option value=\"1\"%s>Curve (Multi-Point Profile)</option>"
             "</select></div>\n",
             current_mode == 0 ? " selected" : "",
             current_mode == 1 ? " selected" : "");
    httpd_resp_send_chunk(req, mode_selector, strlen(mode_selector));
    SEND_CHUNK(req, "</div>\n");
    SEND_CHUNK(req, "</div>\n");  // end card
    
    // Point Parameters Card
    int point_temp = config_store_get_point_temp();
    int point_time = config_store_get_point_time();
    SEND_CHUNK(req, "<div class=\"card\">\n");
    SEND_CHUNK(req, "<h2 style=\"text-align: center; color: #FF6F3C; margin-bottom: 15px;\">Point Regulation</h2>\n");
    SEND_CHUNK(req, "<p class=\"info-text\">Single temperature setpoint for simple regulation</p>\n");
    SEND_CHUNK(req, "<div class=\"param-section\">\n");
    char point_inputs[512];
    snprintf(point_inputs, sizeof(point_inputs), 
             "<div style=\"display: flex; justify-content: center; gap: 30px; flex-wrap: wrap; margin: 20px 0;\">"
             "<div><label style=\"font-weight: 500; margin-right: 10px;\">Temperature (°C):</label> "
             "<input id=\"point_temp\" type=\"number\" min=\"%d\" max=\"%d\" step=\"1\" value=\"%d\" style=\"width: 100px;\"></div>"
             "<div><label style=\"font-weight: 500; margin-right: 10px;\">Time (min):</label> "
             "<input id=\"point_time\" type=\"number\" min=\"0\" max=\"%d\" step=\"1\" value=\"%d\" style=\"width: 100px;\"></div>"
             "</div>\n",
             CFG_TEMP_MIN_C,
             CFG_TEMP_MAX_C,
             point_temp,
             CFG_POINT_TIME_MAX_MIN,
             point_time);
    httpd_resp_send_chunk(req, point_inputs, strlen(point_inputs));
    SEND_CHUNK(req, "</div>\n");
    SEND_CHUNK(req, "</div>\n");  // end card
    
    // PID Parameters Card
    float cur_kp = 0.0f, cur_ki = 0.0f, cur_kd = 0.0f;
    get_pid_gains(&cur_kp, &cur_ki, &cur_kd);
    SEND_CHUNK(req, "<div class=\"card\">\n");
    SEND_CHUNK(req, "<div class=\"param-section\">\n");
    SEND_CHUNK(req, "<h3>PID Controller Parameters</h3>\n");
    char pid_inputs[HTTP_PID_INPUT_BUFFER_SIZE];
    // Display float values directly
    snprintf(pid_inputs, sizeof(pid_inputs), 
             "<div style=\"display: flex; justify-content: center; gap: 20px; flex-wrap: wrap;\">"
             "<div><label>Kp:</label> <input id=\"pid_kp\" type=\"number\" min=\"0\" max=\"%.0f\" step=\"0.1\" value=\"%.1f\"></div>"
             "<div><label>Ki:</label> <input id=\"pid_ki\" type=\"number\" min=\"0\" max=\"%.0f\" step=\"0.1\" value=\"%.1f\"></div>"
             "<div><label>Kd:</label> <input id=\"pid_kd\" type=\"number\" min=\"0\" max=\"%.0f\" step=\"0.1\" value=\"%.1f\"></div>"
             "</div>\n",
             (double)CFG_PID_GAIN_MAX,
             cur_kp,
             (double)CFG_PID_GAIN_MAX,
             cur_ki,
             (double)CFG_PID_GAIN_MAX,
             cur_kd);
    httpd_resp_send_chunk(req, pid_inputs, strlen(pid_inputs));
    SEND_CHUNK(req, "</div>\n");
    
    // PWM & Oven Safety Parameters (1% fixed resolution via 20 ms timer)
    uint32_t cur_pwm_cycle = get_pwm_cycle();
    float cur_max_temp = get_max_temp_c();
    float cur_izone = get_integral_zone_c();
    bool cur_soak_wait = get_soak_wait();

    SEND_CHUNK(req, "<div class=\"param-section\">\n");
    SEND_CHUNK(req, "<h3>PWM &amp; Safety Parameters</h3>\n");
    char pwm_inputs[640];
    snprintf(pwm_inputs, sizeof(pwm_inputs),
             "<div style=\"display: flex; justify-content: center; gap: 18px; flex-wrap: wrap;\">"
             "<div><label>PWM Cycle (sec, min %u for 1%% @ 50Hz):</label> <input id=\"pwm_cycle\" type=\"number\" value=\"%lu\" min=\"%u\" max=\"%u\"></div>"
             "<div><label>Max Temp (&deg;C):</label> <input id=\"max_temp_c\" type=\"number\" value=\"%.0f\" min=\"%.0f\" max=\"%.0f\"></div>"
             "<div><label>I-Zone (&deg;C, 0=off):</label> <input id=\"integral_zone_c\" type=\"number\" value=\"%.1f\" min=\"0\" max=\"%.0f\" step=\"0.5\"></div>"
             "<div><label><input id=\"soak_wait\" type=\"checkbox\" %s> Wait for temp band before soak timer</label></div>"
             "</div>\n",
             (unsigned)CFG_PWM_CYCLE_MIN_SEC,
             (unsigned long)cur_pwm_cycle,
             (unsigned)CFG_PWM_CYCLE_MIN_SEC,
             (unsigned)CFG_PWM_CYCLE_MAX_SEC,
             (double)cur_max_temp,
             (double)CFG_MAX_TEMP_MIN_C,
             (double)CFG_MAX_TEMP_MAX_C,
             (double)cur_izone,
             (double)CFG_INTEGRAL_ZONE_MAX_C,
             cur_soak_wait ? "checked" : "");
    httpd_resp_send_chunk(req, pwm_inputs, strlen(pwm_inputs));
    SEND_CHUNK(req, "</div>\n");
    
    // Buttons
    SEND_CHUNK(req, "<div style=\"text-align: center; margin-top: 20px;\">\n");
    SEND_CHUNK(req, "<button onclick=\"saveToNVS()\" class=\"button btn-primary\">&#128190; Save to NVS</button>\n");
    SEND_CHUNK(req, "<a href=\"/\"><button class=\"button btn-secondary\">&#127968; Home</button></a>\n");
    SEND_CHUNK(req, "</div>\n");
    SEND_CHUNK(req, "</div>\n");  // end card

    // Send IP
    char ip_html[HTTP_IP_BUFFER_SIZE];
    snprintf(ip_html, sizeof(ip_html), "<p class=\"info-text\">IP: %s</p>\n", ip_str);
    SEND_CHUNK(req, ip_html);
    
    SEND_CHUNK(req, "</div>\n");  // end container

    // JavaScript for sending JSON
    SEND_CHUNK(req, "<script>\n");
    SEND_CHUNK(req, "async function loadCurrentMode(){ try{ const r=await fetch('/mode'); const d=await r.json(); if(d.ok){ const sel=document.getElementById('mode_select'); if(sel) sel.value=d.mode; } }catch(e){} }\n");
    SEND_CHUNK(req, "window.addEventListener('load', loadCurrentMode);\n");
    SEND_CHUNK(req, "function saveData(callback) {\n");
    SEND_CHUNK(req, "  let points = [];\n");
    char js_loop[64];
    char js_buf[256];
    snprintf(js_loop, sizeof(js_loop), "  for (let i = 1; i <= %d; i++) {\n", MAX_POINTS);
    SEND_CHUNK(req, js_loop);
    SEND_CHUNK(req, "    let en = document.querySelector(`input[name=\\\"enable${i}\\\"]`);\n");
    SEND_CHUNK(req, "    let enabled = en ? en.checked : false;\n");
    SEND_CHUNK(req, "    let time_min = parseInt(document.querySelector(`input[name=\\\"time${i}\\\"]`).value) || 0;\n");
    SEND_CHUNK(req, "    let start_temp_float = parseFloat(document.querySelector(`input[name=\\\"start_temp${i}\\\"]`).value) || 20.0;\n");
    SEND_CHUNK(req, "    let end_temp_float = parseFloat(document.querySelector(`input[name=\\\"end_temp${i}\\\"]`).value) || 20.0;\n");
    SEND_CHUNK(req, "    // Temperatures as integers (whole degrees)\n");
    /* JS limits mirror config_store.h CFG_* - keep in sync, these are emitted from the macros */
    snprintf(js_buf, sizeof(js_buf), "    let start_temp = Math.max(%d, Math.min(%d, Math.round(start_temp_float)));\n", CFG_TEMP_MIN_C, CFG_TEMP_MAX_C);
    SEND_CHUNK(req, js_buf);
    snprintf(js_buf, sizeof(js_buf), "    let end_temp = Math.max(%d, Math.min(%d, Math.round(end_temp_float)));\n", CFG_TEMP_MIN_C, CFG_TEMP_MAX_C);
    SEND_CHUNK(req, js_buf);
    SEND_CHUNK(req, "    points.push({ enabled, time_min, start_temp, end_temp });\n");
    SEND_CHUNK(req, "  }\n");
    SEND_CHUNK(req, "  fetch('/set', {\n");
    SEND_CHUNK(req, "    method: 'POST',\n");
    SEND_CHUNK(req, "    headers: { 'Content-Type': 'application/json' },\n");
    SEND_CHUNK(req, "    body: JSON.stringify({ points })\n");
    SEND_CHUNK(req, "  }).then(r => { if (callback) callback(); else location.reload(); });\n");
    SEND_CHUNK(req, "}\n");

        SEND_CHUNK(req, "function saveToNVS() {\n");
        SEND_CHUNK(req, "  // Save all configuration: mode, point params, curve points, PID, PWM\n");
        SEND_CHUNK(req, "  let mode_val = document.getElementById('mode_select').value;\n");
        SEND_CHUNK(req, "  let mode = mode_val !== null && mode_val !== undefined ? parseInt(mode_val) : 1;\n");
        SEND_CHUNK(req, "  let point_temp = parseInt(document.getElementById('point_temp').value) || 25;\n");
        SEND_CHUNK(req, "  let point_time = parseInt(document.getElementById('point_time').value) || 60;\n");
        snprintf(js_buf, sizeof(js_buf), "  point_temp = Math.max(%d, Math.min(%d, point_temp));\n", CFG_TEMP_MIN_C, CFG_TEMP_MAX_C);
        SEND_CHUNK(req, js_buf);
        snprintf(js_buf, sizeof(js_buf), "  point_time = Math.max(0, Math.min(%d, point_time));\n", CFG_POINT_TIME_MAX_MIN);
        SEND_CHUNK(req, js_buf);
        SEND_CHUNK(req, "  // Save mode\n");
        SEND_CHUNK(req, "  fetch('/mode', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ mode: mode }) })\n");
        SEND_CHUNK(req, "    .then(r => r.json())\n");
        SEND_CHUNK(req, "  // Save Point parameters\n");
        SEND_CHUNK(req, "  fetch('/point', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ temp: point_temp, time: point_time }) })\n");
        SEND_CHUNK(req, "    .then(r => r.json())\n");
        SEND_CHUNK(req, "  // Save curve points to RAM via /set, then call /save to persist PID and PWM\n");
        SEND_CHUNK(req, "  saveData(function() {\n");
        SEND_CHUNK(req, "    let kp_val = document.getElementById('pid_kp').value;\n");
        SEND_CHUNK(req, "    let ki_val = document.getElementById('pid_ki').value;\n");
        SEND_CHUNK(req, "    let kd_val = document.getElementById('pid_kd').value;\n");
        SEND_CHUNK(req, "    let kp_float = (kp_val === '' || kp_val === null) ? 0.1 : parseFloat(kp_val);\n");
        SEND_CHUNK(req, "    let ki_float = (ki_val === '' || ki_val === null) ? 0.0 : parseFloat(ki_val);\n");
        SEND_CHUNK(req, "    let kd_float = (kd_val === '' || kd_val === null) ? 0.0 : parseFloat(kd_val);\n");
        SEND_CHUNK(req, "    // Clamp to valid range (0.0-1000.0), allowing 0 for Ki and Kd\n");
        snprintf(js_buf, sizeof(js_buf), "    let kp = Math.max(0, Math.min(%.0f, kp_float));\n", (double)CFG_PID_GAIN_MAX);
        SEND_CHUNK(req, js_buf);
        snprintf(js_buf, sizeof(js_buf), "    let ki = Math.max(0, Math.min(%.0f, ki_float));\n", (double)CFG_PID_GAIN_MAX);
        SEND_CHUNK(req, js_buf);
        snprintf(js_buf, sizeof(js_buf), "    let kd = Math.max(0, Math.min(%.0f, kd_float));\n", (double)CFG_PID_GAIN_MAX);
        SEND_CHUNK(req, js_buf);
        SEND_CHUNK(req, "    let pwm_cycle = parseInt(document.getElementById('pwm_cycle').value) || 10;\n");
        snprintf(js_buf, sizeof(js_buf), "    pwm_cycle = Math.max(%u, Math.min(%u, pwm_cycle));\n", (unsigned)CFG_PWM_CYCLE_MIN_SEC, (unsigned)CFG_PWM_CYCLE_MAX_SEC);
        SEND_CHUNK(req, js_buf);
        SEND_CHUNK(req, "    let max_temp_c = parseFloat(document.getElementById('max_temp_c').value) || 150;\n");
        SEND_CHUNK(req, "    let integral_zone_c = parseFloat(document.getElementById('integral_zone_c').value);\n");
        SEND_CHUNK(req, "    if (isNaN(integral_zone_c)) integral_zone_c = 15;\n");
        SEND_CHUNK(req, "    let soak_wait = !!document.getElementById('soak_wait').checked;\n");
        SEND_CHUNK(req, "    // Count enabled curve points\n");
        SEND_CHUNK(req, "    let enabledPoints = 0;\n");
        snprintf(js_buf, sizeof(js_buf), "    for(let i=1; i<=%d; i++){ let en=document.querySelector(`input[name=\\\"enable${i}\\\"]`); if(en && en.checked) enabledPoints++; }\n", MAX_POINTS);
        SEND_CHUNK(req, js_buf);
        SEND_CHUNK(req, "    let body = { pid: { kp: kp, ki: ki, kd: kd }, pwm: { cycle_sec: pwm_cycle }, max_temp_c: max_temp_c, integral_zone_c: integral_zone_c, soak_wait: soak_wait };\n");
        SEND_CHUNK(req, "    fetch('/save', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) }).then(r => r.json()).then(j => { if (j.ok) alert('All configuration saved to NVS\\\\nMode: ' + (mode===0?'Point':'Curve') + '\\\\nPoint: ' + point_temp + '\u00b0C for ' + point_time + 'min\\\\nCurve: ' + enabledPoints + ' points enabled\\\\nPID: kp=' + j.kp + ', ki=' + j.ki + ', kd=' + j.kd + '\\\\nPWM cycle=' + j.pwm_cycle + 's (1% res)\\\\nMax temp=' + j.max_temp_c + '\u00b0C, I-zone=' + j.integral_zone_c + '\u00b0C'); else alert('Save failed: ' + (j.error||'unknown')); }).catch(e => alert('Save failed'));\n");
        SEND_CHUNK(req, "  });\n");
        SEND_CHUNK(req, "}\n");
    SEND_CHUNK(req, "</script>\n");
    
    SEND_CHUNK(req, "</body></html>\n");

    // clang-format on
    // End Response
    httpd_resp_send_chunk(req, NULL, 0);

    return ESP_OK;
}
