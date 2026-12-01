#include <stdio.h>
#include <stdlib.h>
#include <string.h> 
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_spi_flash.h"
#include <esp_http_server.h>
#include "nvs_flash.h"
#include "esp_spiffs.h"
#include <sys/stat.h>
#include "driver/gpio.h"
#include "esp_log.h"
#include "sdkconfig.h"
#include <sys/param.h>
#include "config.h"
#include "locomotion.h"
#include "wifi_setup.h"
#include "websocket_server.h"
#include "telelogs.h"

extern Locomotion locomotion;

httpd_handle_t server = NULL;
struct async_resp_arg {
    httpd_handle_t hd;
    int fd;
};

static const char *TAG = "WebSocket Server"; // TAG for debug

#define INDEX_HTML_PATH "/spiffs/index.html"
#define LOW_RES_PNG_PATH "/spiffs/low_res.png"
#define ROBOT_PNG_PATH "/spiffs/robot.png"

char index_html[24000];
static size_t index_html_size = 0;
ssize_t low_res_size;
char low_res_png[63000];
ssize_t robot_size;
char robot_png[8192];

//char response_data[8192];

static void load_web_page_buffer(void)
{
    esp_vfs_spiffs_conf_t conf = {
        .base_path = "/spiffs",
        .partition_label = NULL,
        .max_files = 5,
        .format_if_mount_failed = true};

    ESP_ERROR_CHECK(esp_vfs_spiffs_register(&conf));

    index_html_size = 0;
    struct stat st;
    if (stat(INDEX_HTML_PATH, &st))
    {
        ESP_LOGE(TAG, "index.html not found");
        return;
    }

    if (st.st_size <= 0 || static_cast<size_t>(st.st_size) > sizeof(index_html)) {
        ESP_LOGE(TAG, "index.html size %ld is outside the HTML buffer capacity (%zu bytes)",
                 static_cast<long>(st.st_size), sizeof(index_html));
        return;
    }

    FILE *fp = fopen(INDEX_HTML_PATH, "r");
    if (fp == nullptr) {
        ESP_LOGE(TAG, "Could not open index.html");
        return;
    }

    const size_t expected_size = static_cast<size_t>(st.st_size);
    const size_t read_size = fread(index_html, 1, expected_size, fp);
    fclose(fp);
    if (read_size != expected_size) {
        ESP_LOGE(TAG, "Could not read the entire index.html");
        return;
    }
    index_html_size = read_size;

    stat(LOW_RES_PNG_PATH, &st);
    low_res_size = st.st_size;
    fp = fopen(LOW_RES_PNG_PATH, "r");
    fread(low_res_png, st.st_size, 1, fp);
    fclose(fp);

    stat(ROBOT_PNG_PATH, &st);
    robot_size = st.st_size;
    fp = fopen(ROBOT_PNG_PATH, "r");
    fread(robot_png, st.st_size, 1, fp);
    fclose(fp);
}

/**
 * GET on /
 */
esp_err_t get_req_handler(httpd_req_t *req)
{
    if (index_html_size == 0) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "index.html unavailable");
    }
    return httpd_resp_send(req, index_html, index_html_size);
}

// GET on /low_res.png
esp_err_t get_req_low_res_handler(httpd_req_t *req)
{
    int response = httpd_resp_send(req, low_res_png, low_res_size);
    return response;
}


// GET on /robot.png
esp_err_t get_req_robot_handler(httpd_req_t *req)
{
    int response = httpd_resp_send(req, robot_png, robot_size);
    return response;
}


static void ws_async_send_wifi_ssid(void *arg)
{
    httpd_ws_frame_t ws_pkt = {0};
    
    char* ssid = read_string_from_nvs("sta_ssid");
    char* password = read_string_from_nvs("sta_password");
    char* teleplot_ip = read_string_from_nvs("teleplot_ip");
    uint16_t pami_actuel; 
    read_u16_from_nvs("pami_id_u16", &pami_actuel);
    uint16_t strat_actuel; 
    read_u16_from_nvs("strat_id", &strat_actuel);

    uint16_t teleplot_port;
    esp_err_t ret = read_u16_from_nvs("teleplot_port", &teleplot_port);
    if(ssid == NULL || password == NULL || teleplot_ip == NULL || ret != ESP_OK) {
        return;
    }

    char buff[256];
    snprintf(buff, 256,  "{\"sta_ssid\":\"%s\", \"sta_password\":\"%s\", \"teleplot_ip\":\"%s\", \"teleplot_port\":%u,\"pami_id\":\"%u\" , \"strat_id\":\"%u\" }", ssid, password, teleplot_ip, teleplot_port, pami_actuel, strat_actuel);
    free(ssid);
    free(password);
    free(teleplot_ip);
    
    ws_pkt.payload = (uint8_t *)buff;
    ws_pkt.len = strlen(buff);
    ws_pkt.type = HTTPD_WS_TYPE_TEXT;
    
    static size_t max_clients = CONFIG_LWIP_MAX_LISTENING_TCP;
    size_t fds = max_clients;
    int client_fds[max_clients];

    ret = httpd_get_client_list(server, &fds, client_fds);

    if (ret != ESP_OK) {
        return;
    }

    for (int i = 0; i < fds; i++) {
        int client_info = httpd_ws_get_fd_info(server, client_fds[i]);
        if (client_info == HTTPD_WS_CLIENT_WEBSOCKET) {
            httpd_ws_send_frame_async(server, client_fds[i], &ws_pkt);
        }
    }
}


void ws_async_send_robot_pos()
{
    httpd_ws_frame_t ws_pkt = {0};

    char buff[100];
    Position pos = locomotion.getPos();
    sprintf(buff, "{\"x\":%02f, \"y\":%02f, \"theta\":%02f}", pos.x, pos.y, pos.theta);
    
    ws_pkt.payload = (uint8_t *)buff;
    ws_pkt.len = strlen(buff);
    ws_pkt.type = HTTPD_WS_TYPE_TEXT;
    
    static size_t max_clients = CONFIG_LWIP_MAX_LISTENING_TCP;
    size_t fds = max_clients;
    int client_fds[max_clients];

    esp_err_t ret = httpd_get_client_list(server, &fds, client_fds);

    if (ret != ESP_OK) {
        return;
    }

    for (int i = 0; i < fds; i++) {
        int client_info = httpd_ws_get_fd_info(server, client_fds[i]);
        if (client_info == HTTPD_WS_CLIENT_WEBSOCKET) {
            httpd_ws_send_frame_async(server, client_fds[i], &ws_pkt);
        }
    }
}



static esp_err_t handle_wifi_credentials(httpd_ws_frame_t* ws_pkt);
static esp_err_t handle_teleplot_server_info(httpd_ws_frame_t* ws_pkt);
static esp_err_t handle_motor_speed(httpd_ws_frame_t* ws_pkt, bool left_motor);
static esp_err_t handle_pami_config(httpd_ws_frame_t* ws_pkt); 
static esp_err_t handle_strat_config(httpd_ws_frame_t* ws_pkt); 

static esp_err_t handle_ws_req(httpd_req_t *req)
{
    if (req->method == HTTP_GET)
    {
        ESP_LOGI(TAG, "Handshake done, the new connection was opened");
        return ESP_OK;
    }

    httpd_ws_frame_t ws_pkt = {0};

    // Calling httpd_ws_recv_frame() with max_len as 0 will give actual frame size in pkt->len.
    esp_err_t ret = httpd_ws_recv_frame(req, &ws_pkt, 0);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "httpd_ws_recv_frame failed to get frame len with %d", ret);
        return ret;
    }

    if (ws_pkt.len)
    {
        ws_pkt.payload = (uint8_t*)malloc(ws_pkt.len+1);
        
        if (ws_pkt.payload == NULL)
        {
            ESP_LOGE(TAG, "Failed to calloc memory for payload_buf");
            return ESP_ERR_NO_MEM;
        }
        
        ret = httpd_ws_recv_frame(req, &ws_pkt, ws_pkt.len);
        if (ret != ESP_OK)
        {
            ESP_LOGE(TAG, "httpd_ws_recv_frame failed with %d", ret);
            free(ws_pkt.payload);
            return ret;
        }
        
        ESP_LOGI(TAG, "frame len is %d", ws_pkt.len);
        if (ws_pkt.type == HTTPD_WS_TYPE_TEXT) {
            ws_pkt.payload[ws_pkt.len] = '\0';  // NULL terminate the string
            ESP_LOGI(TAG, "Got packet with message: %s", ws_pkt.payload);

            const char *payload = reinterpret_cast<const char *>(ws_pkt.payload);

            if (strncmp((char *)ws_pkt.payload, "forward", ws_pkt.len) == 0) {
                locomotion.move(300, 0);
            }
            else if (strncmp((char *)ws_pkt.payload, "backward", ws_pkt.len) == 0) {
                locomotion.move(-300, 0);
            }
            else if (strncmp((char *)ws_pkt.payload, "left", ws_pkt.len) == 0) {
                locomotion.move(0, M_PI_2);
            }
            else if (strncmp((char *)ws_pkt.payload, "right", ws_pkt.len) == 0) {
                locomotion.move(0, -M_PI_2);
            }
            else if (strncmp((char *)ws_pkt.payload, "rightforward", ws_pkt.len) == 0) {
                locomotion.move(150, -M_PI_2/2);
            }
            else if (strncmp((char *)ws_pkt.payload, "dis_step", ws_pkt.len) == 0) {
                locomotion.enableSteppers(false);
            }
            else if (strncmp((char *)ws_pkt.payload, "en_step", ws_pkt.len) == 0) {
                locomotion.enableSteppers(true);
            }
            else if (strncmp(payload, "set_left_speed|", sizeof("set_left_speed|") - 1) == 0) {
                ret = handle_motor_speed(&ws_pkt, true);
            }
            else if (strncmp(payload, "set_right_speed|", sizeof("set_right_speed|") - 1) == 0) {
                ret = handle_motor_speed(&ws_pkt, false);
            }
            else if (strncmp((char *)ws_pkt.payload, "wifi?", ws_pkt.len) == 0) {
                httpd_queue_work(req->handle, ws_async_send_wifi_ssid, NULL);
            }
            else if(ws_pkt.payload[0] == 'W') {
                ret = handle_wifi_credentials(&ws_pkt);
            }
            else if(ws_pkt.payload[0] == 'T') {
                ret = handle_teleplot_server_info(&ws_pkt);
            }
            else if(ws_pkt.payload[0]=='P'){
                ret = handle_pami_config(&ws_pkt); 
            }
            else if(ws_pkt.payload[0]=='S'){
            ret = handle_strat_config(&ws_pkt); 
            } else {
                printf("Hunhandled Wesocket message !!! Stars with %c\n", ws_pkt.payload[0]);
            }
        }
    }

    free(ws_pkt.payload);
    return ret;
}

/**
 * "Wssid|password"
 */
static esp_err_t handle_wifi_credentials(httpd_ws_frame_t* ws_pkt)
{
    size_t len_ssid = 0;
    size_t len_pass = 0;
    
    char* temp = (char*)malloc(ws_pkt->len);
    if(temp == NULL) {return ESP_ERR_NO_MEM;}

    for (size_t i = 0; i < ws_pkt->len; i++)
    {
        if (ws_pkt->payload[i] == '|')
        {
            len_ssid = i - 1;
            len_pass = ws_pkt->len - i - 1;
        }
    }

    if (len_ssid != 0 && len_pass != 0)
    {
        memcpy(temp, ws_pkt->payload + 1, len_ssid);
        temp[len_ssid] = '\0';
        write_string_to_nvs("sta_ssid", temp);
        memcpy(temp, ws_pkt->payload + len_ssid + 2, len_pass);
        temp[len_pass] = '\0';
        write_string_to_nvs("sta_password", temp);
    }
    return ESP_OK;
}

/**
 * "Tip|port"
 */
static esp_err_t handle_teleplot_server_info(httpd_ws_frame_t* ws_pkt)
{
    size_t len_ip = 0;
    size_t len_port = 0;

    char* temp = (char*)malloc(ws_pkt->len);
    if(temp == NULL) {return ESP_ERR_NO_MEM;}

    for (size_t i = 0; i < ws_pkt->len; i++)
    {
        if (ws_pkt->payload[i] == '|')
        {
            len_ip = i - 1;
            len_port = ws_pkt->len - i - 1;
        }
    }

    if (len_ip != 0 && len_port != 0)
    {
        memcpy(temp, ws_pkt->payload + 1, len_ip);
        temp[len_ip] = '\0';
        write_string_to_nvs("teleplot_ip", temp);
        memcpy(temp, ws_pkt->payload + len_ip + 2, len_port);
        temp[len_port] = '\0';
        uint16_t teleplot_port = atoi(temp);
        write_u16_to_nvs("teleplot_port", teleplot_port);
        telelogs_init();
    }
    return ESP_OK;
}

/**
 * "set_left_speed|speed|acceleration" or "set_right_speed|speed|acceleration"
 */
static esp_err_t handle_motor_speed(httpd_ws_frame_t* ws_pkt, bool left_motor)
{
    const char *payload = reinterpret_cast<const char *>(ws_pkt->payload);
    const char *speed_text = strchr(payload, '|') + 1;
    char *end = nullptr;
    const double speed = strtod(speed_text, &end);
    if (end == speed_text || *end != '|' || !std::isfinite(speed)) {
        ESP_LOGW(TAG, "Invalid motor speed");
        return ESP_ERR_INVALID_ARG;
    }

    const char *acceleration_text = end + 1;
    const double acceleration = strtod(acceleration_text, &end);
    if (end == acceleration_text || end != payload + ws_pkt->len ||
        !std::isfinite(acceleration) || acceleration <= 0.0) {
        ESP_LOGW(TAG, "Invalid motor acceleration");
        return ESP_ERR_INVALID_ARG;
    }

    if (left_motor) {
        locomotion.setLeftSpeedMm(speed, acceleration);
    } else {
        locomotion.setRightSpeedMm(speed, acceleration);
    }
    return ESP_OK;
}

// Nom des PAMIS depuis page web vers memoire
static esp_err_t handle_pami_config(httpd_ws_frame_t* ws_pkt) {
    if (ws_pkt->len <= 1) return ESP_FAIL; 

    uint16_t pami_idu16 = ws_pkt->payload[1] - '0';
    esp_err_t err = write_u16_to_nvs("pami_id_u16", pami_idu16);
    if(err != ESP_OK) {
        printf("Error writing PAMI_ID to NVS: %d\n", err);
    } else {
        printf("Mon nouveau numéro %d \n", pami_idu16); 
    }
    

    return ESP_OK; 
}

// Numero de la strat depuis page web vers memoire
static esp_err_t handle_strat_config(httpd_ws_frame_t* ws_pkt) {
    if (ws_pkt->len <= 1) return ESP_FAIL; 

    uint16_t strat_id = ws_pkt->payload[1] - '0';
    esp_err_t err = write_u16_to_nvs("strat_id", strat_id);
    if(err != ESP_OK) {
        printf("Error writing STRAT_ID to NVS: %d\n", err);
    } else {
        printf("Ma nouvelle strat est %d \n", strat_id); 
    }
    

    return ESP_OK; 
}


httpd_handle_t setup_websocket_server(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();

    httpd_uri_t uri_get = {
        .uri = "/",
        .method = HTTP_GET,
        .handler = get_req_handler,
        .user_ctx = NULL};
    
    httpd_uri_t uri_get_low_res = {
        .uri = "/low_res.png",
        .method = HTTP_GET,
        .handler = get_req_low_res_handler,
        .user_ctx = NULL};
    
    httpd_uri_t uri_get_robot = {
        .uri = "/robot.png",
        .method = HTTP_GET,
        .handler = get_req_robot_handler,
        .user_ctx = NULL};

    httpd_uri_t ws = {
        .uri = "/ws",
        .method = HTTP_GET,
        .handler = handle_ws_req,
        .user_ctx = NULL,
        .is_websocket = true};
    
    httpd_handle_t server = NULL;

    if (httpd_start(&server, &config) == ESP_OK)
    {
        httpd_register_uri_handler(server, &uri_get);
        httpd_register_uri_handler(server, &uri_get_low_res);
        httpd_register_uri_handler(server, &uri_get_robot);
        httpd_register_uri_handler(server, &ws);
    }

    return server;
}

void start_web_server()
{
    load_web_page_buffer();
    server = setup_websocket_server();
    ESP_LOGI(TAG, "ESP32 ESP-IDF WebSocket Web Server is running ... ...\n");
}
