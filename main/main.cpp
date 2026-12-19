// GPS local sidereal clock - ESP-IDF version (converted from the Arduino sketch LocalSideralTimeGPS.ino)
//
// - reads NMEA sentences from a GPS on UART1 (RX pin gpsPin)
// - computes Local Sidereal Time, shows UTC time (TMC2) and LST (TMC1) on two TM1637 6 digit displays
// - starts a WiFi access point "GpsSideral" with a tiny DNS (captive portal) and an HTTP server showing the values
//
// main/CMakeLists.txt needs:
//   idf_component_register(SRCS "main.cpp" INCLUDE_DIRS "."
//       REQUIRES driver esp_wifi esp_netif esp_event nvs_flash esp_http_server lwip)

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "esp_http_server.h"
#include "lwip/sockets.h"
#include "dhcpserver/dhcpserver.h"

static const char *TAG = "gpsclock";

// ---------------------------------------------------------------------------------------------
// GPS UART
// ---------------------------------------------------------------------------------------------
static const int gpsPin  = 4;
static const int gpsBaud = 115200;      // (the module may also be at 9600 baud: change here if you get no data)

static int gpsGetData(char *b, int size)
{
    return uart_read_bytes(UART_NUM_1, b, size, pdMS_TO_TICKS(100));
}

static bool gpsBegin()
{
    uart_config_t cfg = {};
    cfg.baud_rate  = gpsBaud;
    cfg.data_bits  = UART_DATA_8_BITS;
    cfg.parity     = UART_PARITY_DISABLE;
    cfg.stop_bits  = UART_STOP_BITS_1;
    cfg.flow_ctrl  = UART_HW_FLOWCTRL_DISABLE;
    cfg.source_clk = UART_SCLK_DEFAULT;
    if (uart_driver_install(UART_NUM_1, 2048, 0, 0, NULL, 0) != ESP_OK) return false;
    if (uart_param_config(UART_NUM_1, &cfg) != ESP_OK) return false;
    if (uart_set_pin(UART_NUM_1, UART_PIN_NO_CHANGE, gpsPin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) return false;
    return true;
}

namespace CGPS {
    // Typical data coming from the gps:
    //$GNGGA,162304.000,4544.97320,N,00450.24199,E,1,07,1.1,152.8,M,50.2,M,,*46
    //$GNGLL,4544.97320,N,00450.24199,E,162304.000,A,A*4D
    //$GNZDA,162304.000,14,10,2025,00,00*4B
    //$GNRMC,162304.000,A,4544.97320,N,00450.24199,E,0.00,0.00,141025,,,A,V*03
    // We extract position from GGA, and time from ZDA / RMC.

    float latitude = NAN, longitude = NAN, altitude = NAN;  // degrees (north and EAST positive), meters. valid once hasPosInfo
    char latitudetxt[30], longitudetxt[30];
    int h = 0, m = 0, s = 0, D = 1, M = 1, Y = 2000;        // UTC. valid once hasTimeInfo is true. Y is e.g. 2025
    volatile bool hasPosInfo = false, hasTimeInfo = false, talking = false;
    char ls[10][100];                                        // last 10 lines received (for the "no GPS yet" page)

    // read n chars as an int. return -1 if they were not n digits. s points after the number on exit
    static int readint(char *&s, int nbchr)
    {
        int res = 0;
        while (--nbchr >= 0) { if (*s < '0' || *s > '9') return -1; res = res * 10 + *s++ - '0'; }
        return res;
    }
    // read an angle in dd(d)mm.frac form, result in degrees. NAN on error. s points after the number on exit
    static float readAngle(char *&s, int nb, char *cpy, size_t cpysize)
    {
        int d = readint(s, nb); if (d == -1) return NAN;
        int mn = readint(s, 2); if (mn == -1) return NAN;
        float dec = 0.0f;
        if (*s == '.')
        {
            s++; float f = 0.1f;
            while (true) { int v = readint(s, 1); if (v < 0) break; dec += v * f; f /= 10.0f; }
        }
        snprintf(cpy, cpysize, "%d:%d'%.1f", d, mn, dec * 60.0f);
        return d + (mn + dec) / 60.0f;
    }
    // find a comma and skip it. true if there was a comma before end
    static bool skipComa(char *&s, char *end)
    {
        while (*s != ',' && s < end) s++;
        if (*s != ',') return false;
        s++; return true;
    }

    // $GNGGA / $GNGLL : position
    static void parsePosition(char *l, char *le, bool isGGA)
    {
        for (int i = isGGA ? 2 : 1; i > 0; i--) if (!skipComa(l, le)) return;   // GGA has a time field before the position
        char latTxt[30], lonTxt[30];
        float lat = readAngle(l, 2, latTxt, sizeof(latTxt)); if (!skipComa(l, le)) return;
        if (*l != 'N') lat = -lat;
        if (!skipComa(l, le)) return;
        float lon = readAngle(l, 3, lonTxt, sizeof(lonTxt)); if (!skipComa(l, le)) return;
        if (*l == 'W') lon = -lon;                       // east is positive (the Arduino version had the sign the other way round)
        for (int i = 0; i < 4; i++) if (!skipComa(l, le)) return;   // skip to the altitude (GGA only)
        char *endp; float alt = strtof(l, &endp); if (endp == l) return;
        if (isnan(lat) || isnan(lon)) return;
        latitude = lat; longitude = lon; altitude = alt;
        strcpy(latitudetxt, latTxt); strcpy(longitudetxt, lonTxt);
        printf("pos %f %f %f\n", latitude, longitude, altitude);
        hasPosInfo = true;
    }
    // $GNZDA,162304.000,14,10,2025,00,00*4B
    static void parseZDA(char *l, char *le)
    {
        if (!skipComa(l, le)) return;
        int th = readint(l, 2), tm = readint(l, 2), ts = readint(l, 2);
        if (th < 0 || tm < 0 || ts < 0) return;
        if (!skipComa(l, le)) return;
        int d = readint(l, 2); if (d == -1) return;
        if (!skipComa(l, le)) return;
        int mo = readint(l, 2); if (mo == -1) return;
        if (!skipComa(l, le)) return;
        int y = readint(l, 4); if (y == -1) return;
        h = th; m = tm; s = ts; D = d; M = mo; Y = y;
        printf("time %d-%d-%d %d:%d:%d\n", Y, M, D, h, m, s);
        hasTimeInfo = true;
    }
    // $GNRMC,145250.200,A,4544.97860,N,00450.23108,E,0.00,0.00,101225,,,A*78
    static void parseRMC(char *l, char *le)
    {
        if (!skipComa(l, le)) return;
        int th = readint(l, 2), tm = readint(l, 2), ts = readint(l, 2);
        if (th < 0 || tm < 0 || ts < 0) return;
        for (int i = 0; i < 8; i++) if (!skipComa(l, le)) return;
        int d = readint(l, 2); if (d == -1) return;
        int mo = readint(l, 2); if (mo == -1) return;
        int y = readint(l, 2); if (y == -1) return;
        h = th; m = tm; s = ts; D = d; M = mo; Y = y + 2000;
        printf("time %d-%d-%d %d:%d:%d\n", Y, M, D, h, m, s);
        hasTimeInfo = true;
    }

    // Task that reads incoming data from GPS and populates the data above
    static void getInfo(void *)
    {
        for (int i = 0; i < 10; i++) ls[i][0] = 0;
        strcpy(latitudetxt, "unknown"); strcpy(longitudetxt, "unknown");
        char b[512]; int sze = 0;
        while (true)
        {
            int r = gpsGetData(b + sze, sizeof(b) - sze - 1);
            if (r < 0) { vTaskDelay(pdMS_TO_TICKS(10)); continue; }
            if (r == 0) continue;
            sze += r; b[sze] = 0;
            while (true)
            {
                char *l = strchr(b, '$');
                if (l == nullptr) { sze = 0; b[0] = 0; break; }                 // garbage only: drop it
                talking = true;
                char *le = strchr(l, '\n');
                if (le == nullptr)                                              // incomplete line: wait for more
                {
                    if (l != b) { sze -= int(l - b); memmove(b, l, sze + 1); }
                    else if (sze >= int(sizeof(b)) - 1) { sze = 0; b[0] = 0; } // line too long: drop it
                    break;
                }
                // remember the line (without the CR LF) for the "no GPS yet" page
                for (int i = 0; i < 9; i++) strcpy(ls[i], ls[i + 1]);
                size_t n = le - l; if (n > 0 && le[-1] == '\r') n--; if (n > 99) n = 99;
                memcpy(ls[9], l, n); ls[9][n] = 0;
                // here, we do have a full line
                if      (memcmp(l, "$GNGGA", 6) == 0) parsePosition(l, le, true);
                else if (memcmp(l, "$GNGLL", 6) == 0) parsePosition(l, le, false);
                else if (memcmp(l, "$GNZDA", 6) == 0) parseZDA(l, le);
                else if (memcmp(l, "$GNRMC", 6) == 0) parseRMC(l, le);
                // drop the line from the buffer
                int used = int(le + 1 - b);
                memmove(b, le + 1, sze - used + 1);
                sze -= used;
            }
        }
    }

    // return true if gps system was started...
    bool begin()
    {
        if (!gpsBegin()) return false;
        xTaskCreate(getInfo, "GPS", 4096, NULL, 2, NULL);
        return true;
    }

    // Compute Local Sidereal Time (in hours)
    static double normalize24(double hours) { hours = fmod(hours, 24.0); if (hours < 0) hours += 24.0; return hours; }
    double localSiderealTime()
    {
        double utHours = h + m / 60.0 + s / 3600.0;

        int month = M, year = Y;
        if (month <= 2) { year -= 1; month += 12; }
        int A = year / 100;
        int B = 2 - A + A / 4;
        double JD = floor(365.25 * (year + 4716)) + floor(30.6001 * (month + 1)) + D + B - 1524.5;   // JD at 0h UT
        JD -= 2451545;
        double GMST_0 = 18.697374558 + 24.06570982441908 * JD;   // GMST at 0h UT (in hours)
        double GMST = GMST_0 + 1.00273790935 * utHours;          // GMST at given UT
        GMST = normalize24(GMST);
        double LST = GMST + longitude * (12.0 / 180.0);          // east longitude in degrees -> hours
        return normalize24(LST);
    }
}

// ---------------------------------------------------------------------------------------------
// TM1637 6 digit display driver (bit banged, same protocol as the Arduino TM1637Display library)
// ---------------------------------------------------------------------------------------------
#define TMC1DIO GPIO_NUM_6
#define TMC1CLK GPIO_NUM_5
#define TMC2DIO GPIO_NUM_8
#define TMC2CLK GPIO_NUM_7

#define SEG_A 0x01
#define SEG_B 0x02
#define SEG_C 0x04
#define SEG_D 0x08
#define SEG_E 0x10
#define SEG_F 0x20
#define SEG_G 0x40
#define SEG_DP 0x80

class TM1637 {
public:
    TM1637(gpio_num_t clk, gpio_num_t dio) : clk_(clk), dio_(dio) {}
    void begin()
    {
        gpio_config_t io = {};
        io.pin_bit_mask = (1ULL << clk_) | (1ULL << dio_);
        io.mode         = GPIO_MODE_INPUT_OUTPUT_OD;   // open drain: level 1 = released (pulled up)
        io.pull_up_en   = GPIO_PULLUP_ENABLE;
        io.pull_down_en = GPIO_PULLDOWN_DISABLE;
        io.intr_type    = GPIO_INTR_DISABLE;
        gpio_config(&io);
        gpio_set_level(clk_, 1); gpio_set_level(dio_, 1);
    }
    void setBrightness(uint8_t brightness, bool on = true) { brightness_ = (brightness & 0x07) | (on ? 0x08 : 0x00); }
    // Note: the data to position mapping is semi inverted on these 6 digit modules, see descramble()
    void setSegments(const uint8_t *segments, uint8_t length, uint8_t pos = 0)
    {
        start(); writeByte(0x40); stop();                                   // auto increment address
        start(); writeByte(0xC0 + (pos & 0x07));
        for (uint8_t k = 0; k < length; k++) writeByte(segments[k]);
        stop();
        start(); writeByte(0x80 + brightness_); stop();                     // display control + brightness
    }
    static uint8_t encodeDigit(uint8_t digit)
    {
        static const uint8_t digitToSegment[] = { 0x3f, 0x06, 0x5b, 0x4f, 0x66, 0x6d, 0x7d, 0x07, 0x7f, 0x6f, 0x77, 0x7c, 0x39, 0x5e, 0x79, 0x71 };
        return digitToSegment[digit & 0x0f];
    }
private:
    static constexpr uint32_t bitDelayUs = 100;
    gpio_num_t clk_, dio_;
    uint8_t brightness_ = 0x0c;
    void delay() { esp_rom_delay_us(bitDelayUs); }
    void start() { gpio_set_level(clk_, 1); gpio_set_level(dio_, 1); delay(); gpio_set_level(dio_, 0); delay(); }
    void stop()  { gpio_set_level(clk_, 0); gpio_set_level(dio_, 0); delay(); gpio_set_level(clk_, 1); delay(); gpio_set_level(dio_, 1); delay(); }
    bool writeByte(uint8_t b)
    {
        for (int i = 0; i < 8; i++)
        {
            gpio_set_level(clk_, 0); delay();
            gpio_set_level(dio_, b & 1); delay();
            gpio_set_level(clk_, 1); delay();
            b >>= 1;
        }
        // acknowledge
        gpio_set_level(clk_, 0); gpio_set_level(dio_, 1); delay();
        gpio_set_level(clk_, 1); delay();
        bool ack = gpio_get_level(dio_) == 0;
        gpio_set_level(clk_, 0); delay();
        return ack;
    }
};

static TM1637 TMC1(TMC1CLK, TMC1DIO);
static TM1637 TMC2(TMC2CLK, TMC2DIO);

static uint8_t *descramble(uint8_t *d, const uint8_t *s)
{
    d[0] = s[2]; d[1] = s[1]; d[2] = s[0];
    d[3] = s[5]; d[4] = s[4]; d[5] = s[3];
    return d;
}

static uint8_t noGPS[] = { 0, SEG_D, SEG_D, SEG_D, SEG_D, SEG_D };

static void mainTask(void *)
{
    TMC1.setBrightness(0x04);
    TMC2.setBrightness(0x04);
    while (true)
    {
        uint8_t t[6];
        if (CGPS::hasTimeInfo)
        {
            uint8_t data[6];
            data[2] = TM1637::encodeDigit(CGPS::h / 10);
            data[1] = TM1637::encodeDigit(CGPS::h % 10) | 0x80;
            data[0] = TM1637::encodeDigit(CGPS::m / 10);
            data[5] = TM1637::encodeDigit(CGPS::m % 10) | 0x80;
            data[4] = TM1637::encodeDigit(CGPS::s / 10);
            data[3] = TM1637::encodeDigit(CGPS::s % 10);
            TMC2.setSegments(data, 6);
            if (CGPS::hasPosInfo)
            {
                double h = CGPS::localSiderealTime();
                data[2] = TM1637::encodeDigit(int(h / 10));
                data[1] = TM1637::encodeDigit(int(fmod(h, 10))) | 0x80;
                h = (h - int(h)) * 60;
                data[0] = TM1637::encodeDigit(int(h / 10));
                data[5] = TM1637::encodeDigit(int(fmod(h, 10))) | 0x80;
                h = (h - int(h)) * 60;
                data[4] = TM1637::encodeDigit(int(h / 10));
                data[3] = TM1637::encodeDigit(int(fmod(h, 10)));
                TMC1.setSegments(data, 6);
            } else {
                descramble(t, noGPS);
                TMC1.setSegments(t, 6);
            }
        } else {
            descramble(t, noGPS);
            TMC1.setSegments(t, 6);
            TMC2.setSegments(t, 6);
        }
        { uint8_t f = noGPS[0]; memmove(noGPS, noGPS + 1, 5); noGPS[5] = f; }   // loop the "waiting" animation

        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

// ---------------------------------------------------------------------------------------------
// DNS: answers every request with our own IP, so phones open the page as a captive portal
// ---------------------------------------------------------------------------------------------
#define DNS_PORT 53
#define ESP_AP_IP "192.168.4.1"

static void dns_server_task(void *)
{
    uint8_t data[512];
    struct sockaddr_in dest_addr = {};
    dest_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    dest_addr.sin_family = AF_INET;
    dest_addr.sin_port = htons(DNS_PORT);

    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (sock < 0 || bind(sock, (struct sockaddr *)&dest_addr, sizeof(dest_addr)) < 0)
    {
        ESP_LOGE(TAG, "DNS server could not start");
        vTaskDelete(NULL);
        return;
    }
    ESP_LOGI(TAG, "DNS Server listening on port %d", DNS_PORT);

    while (true)
    {
        struct sockaddr_in source_addr; socklen_t socklen = sizeof(source_addr);
        int len = recvfrom(sock, data, sizeof(data) - 32, 0, (struct sockaddr *)&source_addr, &socklen);   // keep room for our answer

        if (len > 12) // minimum DNS header length
        {
            // We modify the DNS header in-place to create a response
            data[2] |= 0x80; // QR bit (response)
            data[3] |= 0x80; // RA bit (recursion available)
            data[7] = 1;     // answer count = 1

            // Move to the end of the question section
            int pos = 12;
            while (pos < len && data[pos] != 0) pos += data[pos] + 1;
            pos += 5; // null byte, type and class
            if (pos > len) continue;   // malformed

            // Answer: name (pointer to offset 12), type A, class IN, TTL 60s, length 4
            static const uint8_t answer[] = { 0xC0, 0x0C, 0x00, 0x01, 0x00, 0x01, 0x00, 0x00, 0x00, 0x3C, 0x00, 0x04 };
            memcpy(&data[pos], answer, sizeof(answer));
            pos += sizeof(answer);

            uint32_t ip = inet_addr(ESP_AP_IP);
            memcpy(&data[pos], &ip, 4);
            pos += 4;

            sendto(sock, data, pos, 0, (struct sockaddr *)&source_addr, sizeof(source_addr));
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// ---------------------------------------------------------------------------------------------
// Web pages (body only: esp_http_server adds the HTTP headers)
// ---------------------------------------------------------------------------------------------
static char const page[] =
"<!DOCTYPE html>"
"<html lang=\"en\">"
"<head>"
"    <meta charset=\"UTF-8\">"
"    <meta name=\"viewport\" content=\"width=device-width, initial-scale=1.0\">"
"    <title>Local Sideral Clock</title>"
"    <style>"
"        body {"
"            background-color: black;"
"            color: white;"
"            font-family: Arial, sans-serif;"
"            text-align: center;"
"            margin: 0;"
"            padding: 20px;"
"        }"
"        header {"
"            border-bottom: 1px solid #333;"
"            padding-bottom: 10px;"
"        }"
"    </style>"
"</head>"
"<body>"
"    <header>"
"        <h1>The Local Sideral Time is<br>%02d:%02d:%02d</h1>"
"        <h1>UTC time is<br>%02d:%02d:%02d</h1>"
"        <h1>Latitude<br>%s = %f</h1>"
"        <h1>Longitude<br>%s = %f</h1>"
"        <h1>Altitude<br>%dm</h1>"
"    </header>"
"    <main>"
"      <button onclick=\"location.reload()\">Refresh Page</button>"
"    </main>"
"</body>"
"</html>\n";

static char const page2[] =
"<!DOCTYPE html>"
"<html lang=\"en\">"
"<head>"
"    <meta charset=\"UTF-8\">"
"    <meta name=\"viewport\" content=\"width=device-width, initial-scale=1.0\">"
"    <title>Local Sideral Clock</title>"
"    <style>"
"        body {"
"            background-color: black;"
"            color: white;"
"            font-family: Arial, sans-serif;"
"            text-align: center;"
"            margin: 0;"
"            padding: 20px;"
"        }"
"        header {"
"            border-bottom: 1px solid #333;"
"            padding-bottom: 10px;"
"        }"
"    </style>"
"</head>"
"<body>"
"    <header>"
"        <h1>GPS pas encore actif, reessayez dans quelques secondes</h1>"
"    </header>"
"    <main>"
"      <button onclick=\"location.reload()\">Refresh Page</button>"
"    </main>"
"    <header>"
"        <h1>Last GPS data</h1>"
"    </header>"
"    <main>"
"      <p>%s<br>%s<br>%s<br>%s<br>%s<br>%s<br>%s<br>%s<br>%s<br>%s<br></p>"
"    </main>"
"</body>"
"</html>\n";

static char pagebuf[4096];   // global buffer for writing the page (only used from the http server task)

// Serves the same page for every URL (works with captive portal checks too)
static esp_err_t page_handler(httpd_req_t *req)
{
    ESP_LOGI(TAG, "HTTP request %s", req->uri);
    if (CGPS::hasPosInfo && CGPS::hasTimeInfo)
    {
        double lst = CGPS::localSiderealTime();
        int lsth = int(lst);
        lst = (lst - lsth) * 60;
        int lstm = int(lst);
        lst = (lst - lstm) * 60;
        int lsts = int(lst);
        snprintf(pagebuf, sizeof(pagebuf), page, lsth, lstm, lsts, CGPS::h, CGPS::m, CGPS::s,
                 CGPS::latitudetxt, CGPS::latitude, CGPS::longitudetxt, CGPS::longitude, int(CGPS::altitude));
    } else {
        snprintf(pagebuf, sizeof(pagebuf), page2, CGPS::ls[0], CGPS::ls[1], CGPS::ls[2], CGPS::ls[3], CGPS::ls[4],
                 CGPS::ls[5], CGPS::ls[6], CGPS::ls[7], CGPS::ls[8], CGPS::ls[9]);
    }
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, pagebuf, HTTPD_RESP_USE_STRLEN);
}

static void startWebServer()
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.uri_match_fn = httpd_uri_match_wildcard;
    config.stack_size = 8192;                // printf of floats needs some stack
    config.lru_purge_enable = true;
    httpd_handle_t server = nullptr;
    if (httpd_start(&server, &config) != ESP_OK) { ESP_LOGE(TAG, "HTTP server failed to start"); return; }
    httpd_uri_t uri = {};
    uri.uri = "/*";
    uri.method = HTTP_GET;
    uri.handler = page_handler;
    uri.user_ctx = nullptr;
    httpd_register_uri_handler(server, &uri);
}

// ---------------------------------------------------------------------------------------------
// WiFi access point
// ---------------------------------------------------------------------------------------------
static void startWifiAP()
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_t *ap = esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    wifi_config_t wc = {};
    static const char ssid[] = "GpsSideral";           // open network. To add a password: set wc.ap.password and WIFI_AUTH_WPA2_PSK
    memcpy(wc.ap.ssid, ssid, sizeof(ssid) - 1);
    wc.ap.ssid_len = sizeof(ssid) - 1;
    wc.ap.channel = 1;
    wc.ap.max_connection = 4;
    wc.ap.authmode = WIFI_AUTH_OPEN;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wc));
    ESP_ERROR_CHECK(esp_wifi_start());

    // Tell the DHCP server to hand out our own address as the DNS server (needed for the captive portal DNS)
    esp_netif_dns_info_t dns = {};
    dns.ip.u_addr.ip4.addr = esp_ip4addr_aton(ESP_AP_IP);
    dns.ip.type = ESP_IPADDR_TYPE_V4;
    dhcps_offer_t offerDns = OFFER_DNS;
    esp_netif_dhcps_stop(ap);
    esp_netif_dhcps_option(ap, ESP_NETIF_OP_SET, ESP_NETIF_DOMAIN_NAME_SERVER, &offerDns, sizeof(offerDns));
    esp_netif_set_dns_info(ap, ESP_NETIF_DNS_MAIN, &dns);
    esp_netif_dhcps_start(ap);
}

// ---------------------------------------------------------------------------------------------
extern "C" void app_main(void)
{
    esp_err_t err = nvs_flash_init();     // needed by the WiFi driver
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    TMC1.begin();
    TMC2.begin();
    if (!CGPS::begin()) ESP_LOGE(TAG, "GPS UART failed to start");
    xTaskCreate(mainTask, "main", 4096, NULL, 2, NULL);

    startWifiAP();
    startWebServer();
    xTaskCreate(dns_server_task, "dns", 4096, NULL, 2, NULL);
}
