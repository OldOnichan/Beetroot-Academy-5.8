#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "driver/i2c_master.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "mqtt_client.h"
#include "nvs_flash.h"

static constexpr char WIFI_SSID[] = "OldOnichanWIFI";
static constexpr char WIFI_PASSWORD[] = "123123567";
static constexpr char BROKER[] = "mqtt://broker.hivemq.com";
static constexpr char MY_TOPIC[] = "EMB1/OldOnichan";
static constexpr char PEER_TOPIC[] = "EMB1/teacher/bme280";
static constexpr const char *fields[] = {"temp", "hum", "pres"};
static_assert(sizeof(WIFI_SSID) <= 33 && sizeof(WIFI_PASSWORD) <= 65);
static_assert(sizeof(MY_TOPIC) <= 64 && sizeof(PEER_TOPIC) <= 64);

static i2c_master_bus_handle_t bus;
static i2c_master_dev_handle_t oled;
static uint8_t pixels[8][129];

static i2c_master_dev_handle_t i2c_device(int address) {
    i2c_device_config_t cfg{};
    cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    cfg.device_address = address;
    cfg.scl_speed_hz = 100000;
    i2c_master_dev_handle_t dev;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &cfg, &dev));
    return dev;
}

static void init_i2c() {
    i2c_master_bus_config_t cfg{};
    cfg.i2c_port = 0;
    cfg.sda_io_num = GPIO_NUM_8;
    cfg.scl_io_num = GPIO_NUM_9;
    cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    cfg.glitch_ignore_cnt = 7;
    ESP_ERROR_CHECK(i2c_new_master_bus(&cfg, &bus));
    const int address = i2c_master_probe(bus, 0x3C, 100) == ESP_OK ? 0x3C : 0x3D;
    ESP_ERROR_CHECK(i2c_master_probe(bus, address, 100));
    oled = i2c_device(address);
}
static void init_oled() {
    const uint8_t commands[] = {0,0xae,0xd5,0x80,0xa8,0x3f,0xd3,0,0x40,
        0x20,0x02,0xa1,0xc8,0xda,0x12,0x81,0x7f,0xd9,0xf1,0xdb,0x40,0x8d,0x14,0xa4,0xa6,0xaf};
    ESP_ERROR_CHECK(i2c_master_transmit(oled, commands, sizeof(commands), 100));
}
static void text_line(int page, const char *text) {
    static constexpr char glyphs[] = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz:-.%/ _";
    static constexpr uint8_t font[][5] = {
        {62,81,73,69,62},{0,66,127,64,0},{66,97,81,73,70},{33,65,69,75,49},{24,20,18,127,16},
        {39,69,69,69,57},{60,74,73,73,48},{1,113,9,5,3},{54,73,73,73,54},{6,73,73,41,30},
        {126,17,17,17,126},{127,73,73,73,54},{62,65,65,65,34},{127,65,65,34,28},{127,73,73,73,65},
        {127,9,9,9,1},{62,65,73,73,122},{127,8,8,8,127},{0,65,127,65,0},{32,64,65,63,1},
        {127,8,20,34,65},{127,64,64,64,64},{127,2,12,2,127},{127,4,8,16,127},{62,65,65,65,62},
        {127,9,9,9,6},{62,65,81,33,94},{127,9,25,41,70},{70,73,73,73,49},{1,1,127,1,1},
        {63,64,64,64,63},{31,32,64,32,31},{63,64,56,64,63},{99,20,8,20,99},{7,8,112,8,7},
        {97,81,73,69,67},
        {32,84,84,84,120},{127,72,68,68,56},{56,68,68,68,32},{56,68,68,72,127},{56,84,84,84,24},
        {8,126,9,1,2},{12,82,82,82,62},{127,8,4,4,120},{0,68,125,64,0},{32,64,68,61,0},
        {127,16,40,68,0},{0,65,127,64,0},{124,4,24,4,120},{124,8,4,4,120},{56,68,68,68,56},
        {124,20,20,20,8},{8,20,20,24,124},{124,8,4,4,8},{72,84,84,84,32},{4,63,68,64,32},
        {60,64,64,32,124},{28,32,64,32,28},{60,64,48,64,60},{68,40,16,40,68},{12,80,80,80,60},
        {68,100,84,76,68},{0,54,54,0,0},{8,8,8,8,8},{0,96,96,0,0},{35,19,8,100,98},
        {32,16,8,4,2},{0,0,0,0,0},{64,64,64,64,64}
    };
    static_assert(sizeof(glyphs) - 1 == sizeof(font) / sizeof(font[0]));
    for (int col = 0; *text && col < 21; ++text, ++col) {
        const char *glyph = std::strchr(glyphs, *text);
        if (glyph) {
            std::memcpy(&pixels[page][1 + col * 6], font[glyph - glyphs], 5);
        }
    }
}
static void show_screen() {
    for (uint8_t page = 0; page < 8; ++page) {
        const uint8_t pos[] = {0, uint8_t(0xb0 | page), 0, 0x10};
        pixels[page][0] = 0x40;
        ESP_ERROR_CHECK(i2c_master_transmit(oled, pos, sizeof(pos), 100));
        ESP_ERROR_CHECK(i2c_master_transmit(oled, pixels[page], sizeof(pixels[page]), 100));
    }
}

static i2c_master_dev_handle_t bme;
static void read_reg(uint8_t address, uint8_t *out, size_t size) {
    ESP_ERROR_CHECK(i2c_master_transmit_receive(bme, &address, 1, out, size, 100));
}
static void write_reg(uint8_t address, uint8_t value) {
    uint8_t bytes[] = {address,value};
    ESP_ERROR_CHECK(i2c_master_transmit(bme, bytes, sizeof(bytes), 100));
}

struct Weather { double temperature, humidity, pressure; };
static uint16_t u16(const uint8_t *p) { return uint16_t(p[0] | (p[1]<<8)); }
static int s16(const uint8_t *p) { return int16_t(u16(p)); }
static int s12(int value) { return value >= 2048 ? value-4096 : value; }

static uint8_t calib[26], humid[7];
static void init_weather() {
    const int address = i2c_master_probe(bus, 0x76, 100) == ESP_OK ? 0x76 : 0x77;
    ESP_ERROR_CHECK(i2c_master_probe(bus, address, 100));
    bme = i2c_device(address);
    uint8_t id;
    read_reg(0xd0, &id, 1);
    ESP_ERROR_CHECK(id == 0x60 ? ESP_OK : ESP_ERR_INVALID_RESPONSE);
    for (int i = 0; i < 20; ++i) {
        uint8_t status;
        read_reg(0xf3, &status, 1);
        if ((status & 1) == 0) break;
        vTaskDelay(1);
        ESP_ERROR_CHECK(i == 19 ? ESP_ERR_TIMEOUT : ESP_OK);
    }
    read_reg(0x88, calib, sizeof(calib));
    ESP_ERROR_CHECK(u16(calib + 6) != 0 ? ESP_OK : ESP_ERR_INVALID_RESPONSE);
    read_reg(0xe1, humid, sizeof(humid));
    write_reg(0xf2, 1);
    write_reg(0xf5, 0x80);
    write_reg(0xf4, 0x27);
    vTaskDelay(pdMS_TO_TICKS(30));
}
static Weather read_weather() {
    uint8_t raw[8];
    read_reg(0xf7, raw, sizeof(raw));
    int adc_p = (raw[0]<<12) | (raw[1]<<4) | (raw[2]>>4);
    int adc_t = (raw[3]<<12) | (raw[4]<<4) | (raw[5]>>4);
    int adc_h = (raw[6]<<8) | raw[7];
    double x = (adc_t/16384.0-u16(calib)/1024.0)*s16(calib+2);
    double y = adc_t/131072.0-u16(calib)/8192.0;
    double fine = x + y*y*s16(calib+4);
    double v1 = fine/2.0 - 64000;
    double v2 = v1*v1*s16(calib+16)/32768.0;
    v2 += v1*s16(calib+14)*2;
    v2 = v2/4 + s16(calib+12)*65536.0;
    v1 = (s16(calib+10)*v1*v1/524288.0+s16(calib+8)*v1)/524288.0;
    v1 = (1+v1/32768.0)*u16(calib+6);
    double pressure = 0;
    if (v1 != 0) {
        pressure = (1048576-adc_p-v2/4096.0)*6250/v1;
        pressure += (s16(calib+22)*pressure*pressure/2147483648.0
            +pressure*s16(calib+20)/32768.0+s16(calib+18))/16.0;
    }
    double h = fine-76800;
    int h4 = s12((humid[3]<<4) | (humid[4]&15));
    int h5 = s12((humid[5]<<4) | (humid[4]>>4));
    h = (adc_h-(h4*64.0+h5/16384.0*h))*
        (s16(humid)/65536.0*(1+int8_t(humid[6])/67108864.0*h*(1+humid[2]/67108864.0*h)));
    h *= 1-calib[25]*h/524288.0;
    return {fine/5120, std::clamp(h,0.0,100.0), pressure/100};
}

struct Reading {
    int field;
    double value;
};

static QueueHandle_t readings;
static EventGroupHandle_t network;
static constexpr EventBits_t wifi_ready = BIT0;
static constexpr EventBits_t mqtt_ready = BIT1;
static esp_mqtt_client_handle_t mqtt_client;
static char publish_topics[3][72];
static char subscribe_topics[3][72];

static void show_weather(const char *topic, const Weather &weather, const char *status) {
    std::memset(pixels, 0, sizeof(pixels));

    char line[24];
    const char *separator = std::strchr(topic, '/');
    int page = 0;
    if (separator) {
        std::snprintf(line, sizeof(line), "%.*s", static_cast<int>(separator - topic), topic);
        text_line(page++, line);
        topic = separator + 1;
    }
    while (*topic && page < 4) {
        std::snprintf(line, sizeof(line), "%.21s", topic);
        text_line(page++, line);
        topic += std::strlen(line);
    }

    std::snprintf(line, sizeof(line), "T: %.1f C", weather.temperature);
    text_line(4, line);
    std::snprintf(line, sizeof(line), "H: %.1f %%", weather.humidity);
    text_line(5, line);
    std::snprintf(line, sizeof(line), "P: %.1f hPa", weather.pressure);
    text_line(6, line);
    text_line(7, status);
    show_screen();
}

static void wifi_handler(void *, esp_event_base_t base, int32_t id, void *) {
    if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        xEventGroupSetBits(network, wifi_ready);
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        xEventGroupClearBits(network, wifi_ready | mqtt_ready);
        esp_wifi_connect();
    }
}

static void init_wifi() {
    esp_err_t result = nvs_flash_init();
    if (result == ESP_ERR_NVS_NO_FREE_PAGES || result == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        result = nvs_flash_init();
    }
    ESP_ERROR_CHECK(result);
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_ERROR_CHECK(esp_netif_create_default_wifi_sta() ? ESP_OK : ESP_ERR_NO_MEM);

    wifi_init_config_t config = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&config));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_handler, nullptr));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_handler, nullptr));

    wifi_config_t wifi{};
    std::memcpy(wifi.sta.ssid, WIFI_SSID, sizeof(WIFI_SSID) - 1);
    std::memcpy(wifi.sta.password, WIFI_PASSWORD, sizeof(WIFI_PASSWORD) - 1);
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi));
    ESP_ERROR_CHECK(esp_wifi_start());
}

static void receive_reading(esp_mqtt_event_handle_t event) {
    char payload[24];
    if (!event->topic || !event->data || event->current_data_offset != 0
        || event->data_len != event->total_data_len || event->data_len <= 0
        || event->data_len >= static_cast<int>(sizeof(payload))
        || std::memchr(event->data, 0, event->data_len)) {
        return;
    }

    for (int i = 0; i < 3; ++i) {
        const int length = static_cast<int>(std::strlen(subscribe_topics[i]));
        if (event->topic_len != length || std::memcmp(event->topic, subscribe_topics[i], length)) {
            continue;
        }

        std::memcpy(payload, event->data, event->data_len);
        payload[event->data_len] = '\0';
        char *end;
        const double value = std::strtod(payload, &end);
        if (end == payload || !std::isfinite(value) || std::fabs(value) >= 1000000.0) {
            return;
        }
        while (std::isspace(static_cast<unsigned char>(*end))) {
            ++end;
        }
        if (*end != '\0') {
            return;
        }

        std::printf("%s = %.2f\n", subscribe_topics[i], value);
        const Reading reading{i, value};
        if (xQueueSend(readings, &reading, 0) != pdPASS) {
            std::puts("MQTT receive queue full");
        }
        return;
    }
}

static void mqtt_handler(void *, esp_event_base_t, int32_t id, void *data) {
    auto event = static_cast<esp_mqtt_event_handle_t>(data);
    if (id == MQTT_EVENT_CONNECTED) {
        for (const auto &topic : subscribe_topics) {
            if (esp_mqtt_client_subscribe(event->client, topic, 0) < 0) {
                std::printf("Subscribe failed: %s\n", topic);
            }
        }
        xEventGroupSetBits(network, mqtt_ready);
        std::puts("MQTT connected");
    } else if (id == MQTT_EVENT_DISCONNECTED) {
        xEventGroupClearBits(network, mqtt_ready);
        std::puts("MQTT disconnected");
    } else if (id == MQTT_EVENT_DATA) {
        receive_reading(event);
    }
}

static void start_mqtt() {
    esp_mqtt_client_config_t config{};
    config.broker.address.uri = BROKER;
    mqtt_client = esp_mqtt_client_init(&config);
    ESP_ERROR_CHECK(mqtt_client ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(esp_mqtt_client_register_event(mqtt_client, MQTT_EVENT_ANY, mqtt_handler, nullptr));
    ESP_ERROR_CHECK(esp_mqtt_client_start(mqtt_client));
}

static void publish_weather(const Weather &weather) {
    const double values[] = {weather.temperature, weather.humidity, weather.pressure};
    for (int i = 0; i < 3; ++i) {
        char payload[24];
        std::snprintf(payload, sizeof(payload), "%.2f", values[i]);
        if (esp_mqtt_client_enqueue(mqtt_client, publish_topics[i], payload, 0, 0, 0, true) < 0) {
            std::printf("Publish failed: %s\n", publish_topics[i]);
        }
    }
}

extern "C" void app_main() {
    init_i2c();
    init_oled();
    init_weather();

    for (int i = 0; i < 3; ++i) {
        std::snprintf(publish_topics[i], sizeof(publish_topics[i]), "%s/%s", MY_TOPIC, fields[i]);
        std::snprintf(subscribe_topics[i], sizeof(subscribe_topics[i]), "%s/%s", PEER_TOPIC, fields[i]);
    }
    readings = xQueueCreate(12, sizeof(Reading));
    network = xEventGroupCreate();
    ESP_ERROR_CHECK(readings && network ? ESP_OK : ESP_ERR_NO_MEM);
    init_wifi();

    double remote[3]{};
    TickType_t updated[3]{};
    unsigned seen = 0;
    TickType_t next = xTaskGetTickCount();

    while (true) {
        const EventBits_t bits = xEventGroupGetBits(network);
        if ((bits & wifi_ready) && !mqtt_client) {
            start_mqtt();
        }

        const Weather local = read_weather();
        const bool connected = (bits & (wifi_ready | mqtt_ready)) == (wifi_ready | mqtt_ready);
        const TickType_t now = xTaskGetTickCount();
        if (connected) {
            publish_weather(local);
            Reading reading;
            while (xQueueReceive(readings, &reading, 0) == pdPASS) {
                remote[reading.field] = reading.value;
                updated[reading.field] = now;
                seen |= 1u << reading.field;
            }
        } else {
            seen = 0;
            xQueueReset(readings);
        }
        for (int i = 0; i < 3; ++i) {
            if (now - updated[i] >= pdMS_TO_TICKS(10000)) {
                seen &= ~(1u << i);
            }
        }

        if (seen == 7) {
            show_weather(PEER_TOPIC, Weather{remote[0], remote[1], remote[2]}, "REMOTE");
        } else {
            show_weather(MY_TOPIC, local, connected ? "LOCAL" : "OFFLINE");
        }
        xTaskDelayUntil(&next, pdMS_TO_TICKS(1000));
    }
}
