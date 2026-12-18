#include "app/web_server.h"

#include <atomic>
#include <esp_http_server.h>
#include <strings.h>
#include <sys/socket.h>

#include "app/page_messages.h"
#include "app/params.h"
#include "app/telemetry.h"
#include "app/wifi_setup.h"
#include "config.h"
#include "control/control.h"

constexpr BaseType_t  TASK_CORE     = 0;
constexpr UBaseType_t TASK_PRIORITY = 5;
constexpr uint32_t    TASK_STACK    = 6144;

constexpr uint32_t FRAME_MS         = 50;       // live data goes out 20 times a second...
constexpr uint32_t STATUS_EVERY     = 5;        // ...and the status with every 5th frame
constexpr size_t   CHART_POINTS_MAX = 16;       // per frame; normally there are 5
constexpr size_t   SOCKETS_MAX      = 5;

// The page, web/index.html. The build puts the file into the firmware.
extern const uint8_t pageStart[] asm("_binary_web_index_html_start");
extern const uint8_t pageEnd[] asm("_binary_web_index_html_end");

static httpd_handle_t server = nullptr;
static std::atomic<int> clientCount{0};

// The web task fills these two messages and the server's own task sends them. A message is filled again only after it
// has gone out, so on a slow network live data is dropped and does not pile up.
constexpr uint8_t FRAME_CHART  = 1;             // the type of a binary message, its first byte
constexpr size_t  CHART_HEADER = 4;             // bytes: the type, the number of points, points dropped, 0
static uint8_t chartFrame[CHART_HEADER + CHART_POINTS_MAX * sizeof(ChartSample)];
static size_t chartFrameLength = 0;
static std::atomic<bool> chartPending{false};
static char statusText[1024];
static std::atomic<bool> statusPending{false};

static char paramsText[7000];                   // used by the server's task only

int webClients() {
    return clientCount;
}

// --- Commands from the page ---

static void sendParams(httpd_req_t *request) {
    const size_t length = paramsMessage(paramsText, sizeof(paramsText));
    if (length == 0) {
        Serial.println("[balancer] the table of parameters does not fit into paramsText in app/web_server.cpp");
        return;
    }
    httpd_ws_frame_t frame = {};
    frame.type = HTTPD_WS_TYPE_TEXT;
    frame.payload = (uint8_t *)paramsText;
    frame.len = length;
    httpd_ws_send_frame(request, &frame);
}

// One command per message:
//     d <v> <w>          drive: speed in m/s, turn rate in deg/s; sent 20 times a second while a control is held
//     stop               motors off
//     arm                start, if WEB_START_ALLOWED
//     kick               a test push
//     turn <deg>         turn on the spot, left positive
//     sel <0|1|2>        the controller: PID, LQR, neural network
//     set <key> <value>  change a parameter
//     defaults           put all parameters back to the values of config.h
//     params             send the table of parameters
static void handleCommand(httpd_req_t *request, const char *line) {
    float a = 0, b = 0;
    char key[20];
    if (sscanf(line, "d %f %f", &a, &b) == 2) {
        if (isfinite(a) && isfinite(b)) {
            controlDrive(a, b);
        }
    } else if (strcmp(line, "stop") == 0) {
        controlStop();
    } else if (strcmp(line, "arm") == 0) {
        if (WEB_START_ALLOWED) {
            controlArm();
        }
    } else if (strcmp(line, "kick") == 0) {
        controlKick();
    } else if (sscanf(line, "turn %f", &a) == 1) {
        if (isfinite(a)) {
            controlTurn(constrain(a, -720.0f, 720.0f));
        }
    } else if (sscanf(line, "sel %f", &a) == 1) {
        const int which = (int)a;
        if (which >= 0 && which <= 2) {
            controlSelect(static_cast<Controller>(which));
        }
    } else if (sscanf(line, "set %19s %f", key, &a) == 2) {
        paramsSet(key, a);
        sendParams(request);
    } else if (strcmp(line, "defaults") == 0) {
        paramsRestoreDefaults();
        sendParams(request);
    } else if (strcmp(line, "params") == 0) {
        sendParams(request);
    }
}

// --- Who may connect ---

static bool isLocalhost(const char *host) {
    for (const char *local : {"localhost", "127.0.0.1"}) {
        const size_t length = strlen(local);
        if (strncmp(host, local, length) == 0 && (host[length] == '\0' || host[length] == ':')) {
            return true;
        }
    }
    return false;
}

// Keeps other web sites away from the robot.
//
// Any site that is open in a browser on the same network could open this WebSocket and start the robot behind your
// back. But a browser always says in the Origin header which site is asking. Two are let in: the robot's own page, and
// a page served from your own computer (tools/page_preview.py).
//
// Programs that are not browsers send no Origin and are let in as well. So this is not a password: whoever is on the
// robot's network can command it.
static bool originAllowed(httpd_req_t *request) {
    if (httpd_req_get_hdr_value_len(request, "Origin") == 0) {
        return true;
    }
    char origin[80];
    if (httpd_req_get_hdr_value_str(request, "Origin", origin, sizeof(origin)) != ESP_OK) {
        return false;               // longer than either of the two can be
    }
    const char *separator = strstr(origin, "://");
    const char *host = separator != nullptr ? separator + 3 : origin;
    if (isLocalhost(host)) {
        return true;
    }
    char ownHost[80];               // the address the browser used to reach the robot
    return httpd_req_get_hdr_value_str(request, "Host", ownHost, sizeof(ownHost)) == ESP_OK &&
           strcasecmp(host, ownHost) == 0;
}

// --- The HTTP server ---

static esp_err_t onPage(httpd_req_t *request) {
    httpd_resp_set_type(request, "text/html; charset=utf-8");
    httpd_resp_set_hdr(request, "Cache-Control", "no-cache");
    return httpd_resp_send(request, (const char *)pageStart, pageEnd - pageStart);
}

// Sends all the bytes, or returns an error if the network takes nothing for a second (send_wait_timeout).
//
// The server's own function may send only a part of a message when the network stalls, and the server does not notice.
// The next message would then start in the middle of this one, and the page could not read either.
static int sendAll(httpd_handle_t, int socket, const char *data, size_t length, int flags) {
    size_t sent = 0;
    while (sent < length) {
        const int n = send(socket, data + sent, length - sent, flags);
        if (n <= 0) {
            return HTTPD_SOCK_ERR_FAIL;
        }
        sent += n;
    }
    return (int)sent;
}

static esp_err_t onWebSocket(httpd_req_t *request) {
    if (request->method == HTTP_GET) {
        // A new connection. An error returned here closes it before it can send a command.
        if (!originAllowed(request)) {
            return ESP_FAIL;
        }
        return httpd_sess_set_send_override(request->handle, httpd_req_to_sockfd(request), sendAll);
    }
    uint8_t buffer[64];
    httpd_ws_frame_t frame = {};
    frame.payload = buffer;
    const esp_err_t result = httpd_ws_recv_frame(request, &frame, sizeof(buffer) - 1);
    if (result != ESP_OK) {
        return result;              // too long or broken: the server closes the connection
    }
    if (frame.type == HTTPD_WS_TYPE_TEXT) {
        buffer[frame.len] = '\0';
        handleCommand(request, (const char *)buffer);
    }
    return ESP_OK;
}

static bool startServer() {
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.core_id = TASK_CORE;
    config.task_priority = TASK_PRIORITY;
    config.stack_size = 8192;
    config.max_open_sockets = SOCKETS_MAX;
    config.lru_purge_enable = true;         // if all sockets are taken, a new page replaces the one quiet for longest
    config.recv_wait_timeout = 3;           // seconds
    config.send_wait_timeout = 1;
    if (httpd_start(&server, &config) != ESP_OK) {
        return false;
    }

    httpd_uri_t page = {};
    page.uri = "/";
    page.method = HTTP_GET;
    page.handler = onPage;
    httpd_register_uri_handler(server, &page);

    httpd_uri_t socket = {};
    socket.uri = "/ws";
    socket.method = HTTP_GET;
    socket.handler = onWebSocket;
    socket.is_websocket = true;
    httpd_register_uri_handler(server, &socket);
    return true;
}

// --- Live data to the pages ---

static bool sendFrame(int socket, httpd_ws_type_t type, uint8_t *data, size_t length) {
    httpd_ws_frame_t frame = {};
    frame.type = type;
    frame.payload = data;
    frame.len = length;
    return httpd_ws_send_frame_async(server, socket, &frame) == ESP_OK;
}

// Sends the waiting messages to every page. It runs in the server's task, the only one that writes to the sockets.
static void sendPending(void *) {
    size_t count = SOCKETS_MAX;
    int sockets[SOCKETS_MAX];
    if (httpd_get_client_list(server, &count, sockets) != ESP_OK) {
        count = 0;
    }
    int pages = 0;
    for (size_t i = 0; i < count; i++) {
        if (httpd_ws_get_fd_info(server, sockets[i]) != HTTPD_WS_CLIENT_WEBSOCKET) {
            continue;
        }
        pages++;
        bool ok = true;
        if (chartPending) {
            ok = sendFrame(sockets[i], HTTPD_WS_TYPE_BINARY, chartFrame, chartFrameLength);
        }
        if (ok && statusPending) {
            ok = sendFrame(sockets[i], HTTPD_WS_TYPE_TEXT, (uint8_t *)statusText, strlen(statusText));
        }
        if (!ok) {
            // Do not wait for a page that cannot take its data: the drive commands of the others would wait with it.
            httpd_sess_trigger_close(server, sockets[i]);
        }
    }
    clientCount = pages;
    chartPending = false;
    statusPending = false;
}

// Returns true if there is something new to send.
static bool prepareChart() {
    if (chartPending) {
        return false;               // the last message has not gone out yet
    }
    // The points are read even if nobody is connected, so that the first page does not get old ones.
    uint32_t dropped = 0;
    const size_t points = telemetryRead((ChartSample *)(chartFrame + CHART_HEADER), CHART_POINTS_MAX, &dropped);
    if (points == 0 || clientCount == 0) {
        return false;
    }
    chartFrame[0] = FRAME_CHART;
    chartFrame[1] = (uint8_t)points;
    chartFrame[2] = (uint8_t)min(dropped, (uint32_t)255);
    chartFrame[3] = 0;
    chartFrameLength = CHART_HEADER + points * sizeof(ChartSample);
    chartPending = true;
    return true;
}

// The status is prepared even if nobody is connected: the pages are counted while it is sent.
static bool prepareStatus() {
    static uint32_t frames = 0;
    if (++frames % STATUS_EVERY != 0 || statusPending) {
        return false;
    }
    if (statusMessage(statusText, sizeof(statusText)) == 0) {
        return false;
    }
    statusPending = true;
    return true;
}

static void webTask(void *) {
    wifiStart();
    const bool serving = startServer();
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(FRAME_MS));
        wifiKeepJoined(millis());
        if (!serving) {
            continue;
        }
        const bool chart = prepareChart();
        const bool status = prepareStatus();
        if ((chart || status) && httpd_queue_work(server, sendPending, nullptr) != ESP_OK) {
            chartPending = false;
            statusPending = false;
        }
    }
}

void webBegin() {
    // This task starts Wi-Fi itself, so the radio's interrupts stay on its core.
    xTaskCreatePinnedToCore(webTask, "web", TASK_STACK, nullptr, TASK_PRIORITY, nullptr, TASK_CORE);
}
