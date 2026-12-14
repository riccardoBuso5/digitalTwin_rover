#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdbool.h>
#include <fcntl.h>
#include <errno.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_wifi.h"
#include "lwip/sockets.h"

// Carica le credenziali locali (escluse da Git) oppure il template di esempio
#if defined(__has_include) && __has_include("config.h")
    #include "config.h"
#else
    #include "wifi_example.h"
#endif

// Pin L298N - Driver Motore Anteriore
#define ANT_ENA_PIN 5
#define ANT_IN1_PIN 18 // SX ANT AVANTI
#define ANT_IN2_PIN 19 // SX ANT INDIETRO
#define ANT_IN3_PIN 16 // DX ANT AVANTI
#define ANT_IN4_PIN 17 // DX ANT INDIETRO
#define ANT_ENB_PIN 4

// Pin L298N - Driver Motore Posteriore
#define POST_ENA_PIN 23
#define POST_IN1_PIN 25 // SX POST AVANTI
#define POST_IN2_PIN 26 // SX POST INDIETRO
#define POST_IN3_PIN 21 // DX POST AVANTI
#define POST_IN4_PIN 22 // DX POST INDIETRO
#define POST_ENB_PIN 27

// LED indicatore rilevamento ostacolo e stato Wi-Fi (onboard ESP32)
#define LED_OSTACOLO_PIN 2

// Configurazione UART0 (per Wokwi RFC2217 e cavo USB)
#define UART_PORT      UART_NUM_0
#define UART_BAUD_RATE 115200
#define BUF_SIZE       256

// Configurazione PWM
#define PWM_FREQ_HZ    1000
#define PWM_RESOLUTION LEDC_TIMER_8_BIT

// Timeout failsafe: se non arrivano comandi per 500 ms, ferma tutto
#define CMD_TIMEOUT_US 500000LL

static const char *TAG = "ROVER_TWIN";

static float clamp_f(float val, float min_val, float max_val) {
    if (val < min_val) return min_val;
    if (val > max_val) return max_val;
    return val;
}

static void init_gpio_and_pwm(void) {
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << ANT_IN1_PIN)  | (1ULL << ANT_IN2_PIN)  |
                        (1ULL << ANT_IN3_PIN)  | (1ULL << ANT_IN4_PIN)  |
                        (1ULL << POST_IN1_PIN) | (1ULL << POST_IN2_PIN) |
                        (1ULL << POST_IN3_PIN) | (1ULL << POST_IN4_PIN) |
                        (1ULL << LED_OSTACOLO_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf);

    ledc_timer_config_t ledc_timer = {
        .speed_mode       = LEDC_LOW_SPEED_MODE,
        .timer_num        = LEDC_TIMER_0,
        .duty_resolution  = PWM_RESOLUTION,
        .freq_hz          = PWM_FREQ_HZ,
        .clk_cfg          = LEDC_AUTO_CLK
    };
    ledc_timer_config(&ledc_timer);

    const int en_pins[4] = { ANT_ENA_PIN, ANT_ENB_PIN, POST_ENA_PIN, POST_ENB_PIN };
    for (int ch = 0; ch < 4; ch++) {
        ledc_channel_config_t ledc_ch = {
            .speed_mode     = LEDC_LOW_SPEED_MODE,
            .channel        = (ledc_channel_t)ch,
            .timer_sel      = LEDC_TIMER_0,
            .intr_type      = LEDC_INTR_DISABLE,
            .gpio_num       = en_pins[ch],
            .duty           = 0,
            .hpoint         = 0
        };
        ledc_channel_config(&ledc_ch);
    }
}

static void init_uart(void) {
    uart_config_t uart_config = {
        .baud_rate = UART_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT
    };
    uart_driver_install(UART_PORT, BUF_SIZE * 2, 0, 0, NULL, 0);
    uart_param_config(UART_PORT, &uart_config);
}

static void pilota_singolo_motore(int in_avanti, int in_indietro, ledc_channel_t ch, float vel) {
    if (fabsf(vel) < 5.0f) {
        gpio_set_level(in_avanti, 0);
        gpio_set_level(in_indietro, 0);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, ch, 0);
    } else {
        gpio_set_level(in_avanti, vel > 0.0f ? 1 : 0);
        gpio_set_level(in_indietro, vel < 0.0f ? 1 : 0);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, ch, (uint32_t)fabsf(vel));
    }
    ledc_update_duty(LEDC_LOW_SPEED_MODE, ch);
}

static void muovi_motori(float linear_x, float angular_z, int ostacolo) {
    float left  = clamp_f((linear_x - angular_z * 0.5f) * 255.0f, -255.0f, 255.0f);
    float right = clamp_f((linear_x + angular_z * 0.5f) * 255.0f, -255.0f, 255.0f);

    pilota_singolo_motore(ANT_IN1_PIN,  ANT_IN2_PIN,  LEDC_CHANNEL_0, left);
    pilota_singolo_motore(POST_IN1_PIN, POST_IN2_PIN, LEDC_CHANNEL_2, left);

    pilota_singolo_motore(ANT_IN3_PIN,  ANT_IN4_PIN,  LEDC_CHANNEL_1, right);
    pilota_singolo_motore(POST_IN3_PIN, POST_IN4_PIN, LEDC_CHANNEL_3, right);

    gpio_set_level(LED_OSTACOLO_PIN, ostacolo ? 1 : 0);
}

static void test_avvio_motori(void) {
    muovi_motori(0.6f, 0.0f, 1);
    vTaskDelay(pdMS_TO_TICKS(500));

    muovi_motori(0.0f, 0.0f, 0);
    vTaskDelay(pdMS_TO_TICKS(200));

    muovi_motori(-0.6f, 0.0f, 1);
    vTaskDelay(pdMS_TO_TICKS(500));

    muovi_motori(0.0f, 0.0f, 0);
}

// Funzione unica per interpretare il pacchetto ASCII sia da UART0 che da UDP
static bool elabora_comando(const char *cmd_str, int64_t *last_cmd_time, bool *motori_attivi) {
    float linear_x = 0.0f;
    float angular_z = 0.0f;
    int ostacolo = 0;

    int parsed = sscanf(cmd_str, "%f,%f,%d", &linear_x, &angular_z, &ostacolo);
    if (parsed >= 2) {
        if (parsed == 2) {
            ostacolo = (fabsf(angular_z) > 0.05f || fabsf(linear_x) < 0.1f) ? 1 : 0;
        }
        muovi_motori(linear_x, angular_z, ostacolo);
        *last_cmd_time = esp_timer_get_time();
        *motori_attivi = (fabsf(linear_x) > 0.01f || fabsf(angular_z) > 0.01f);
        return true;
    }
    return false;
}

static void wifi_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data) {
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        ESP_LOGW(TAG, "Wi-Fi disconnesso, riconnessione...");
        esp_wifi_connect();
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "Wi-Fi connesso! IP del Rover: " IPSTR, IP2STR(&event->ip_info.ip));
        for (int i = 0; i < 2; i++) {
            gpio_set_level(LED_OSTACOLO_PIN, 1);
            vTaskDelay(pdMS_TO_TICKS(150));
            gpio_set_level(LED_OSTACOLO_PIN, 0);
            vTaskDelay(pdMS_TO_TICKS(150));
        }
    }
}

// Restituisce il descrittore del socket UDP oppure -1 se il Wi-Fi non e' configurato
static int init_wifi_and_udp(void) {
    // Se si usa il file di esempio senza credenziali reali, avvia solo in modalita' UART0
    if (strlen(WIFI_SSID) == 0 || strcmp(WIFI_SSID, "INSERISCI_SSID_WIFI") == 0) {
        ESP_LOGI(TAG, "Nessun Wi-Fi configurato: modalita' solo UART0 (Wokwi/USB)");
        return -1;
    }

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }

    esp_netif_init();
    esp_event_loop_create_default();
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_wifi_init(&cfg);

    esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL);
    esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL);

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = WIFI_SSID,
            .password = WIFI_PASS,
        },
    };
    esp_wifi_set_mode(WIFI_MODE_STA);
    esp_wifi_set_config(WIFI_IF_STA, &wifi_config);
    esp_wifi_start();
    esp_wifi_set_ps(WIFI_PS_NONE);

    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (sock >= 0) {
        struct sockaddr_in server_addr = {
            .sin_family = AF_INET,
            .sin_addr.s_addr = htonl(INADDR_ANY),
            .sin_port = htons(UDP_PORT)
        };
        bind(sock, (struct sockaddr *)&server_addr, sizeof(server_addr));

        int flags = fcntl(sock, F_GETFL, 0);
        fcntl(sock, F_SETFL, flags | O_NONBLOCK);
    }
    return sock;
}

void app_main(void) {
    init_gpio_and_pwm();
    init_uart();
    test_avvio_motori();

    int udp_sock = init_wifi_and_udp();

    char uart_line[BUF_SIZE];
    int uart_idx = 0;
    uint8_t byte;

    char udp_buf[128];
    struct sockaddr_in source_addr;
    socklen_t socklen = sizeof(source_addr);

    int64_t last_cmd_time = esp_timer_get_time();
    bool motori_attivi = false;

    while (1) {
        // 1. Ascolto non bloccante da UART0 (Wokwi RFC2217 o cavo USB)
        while (uart_read_bytes(UART_PORT, &byte, 1, 0) > 0) {
            if (byte == '\n' || byte == '\r') {
                if (uart_idx > 0) {
                    uart_line[uart_idx] = '\0';
                    elabora_comando(uart_line, &last_cmd_time, &motori_attivi);
                    uart_idx = 0;
                }
            } else if (uart_idx < BUF_SIZE - 1) {
                uart_line[uart_idx++] = (char)byte;
            }
        }

        // 2. Ascolto non bloccante da Wi-Fi UDP (Rover reale senza fili)
        if (udp_sock >= 0) {
            int len = recvfrom(udp_sock, udp_buf, sizeof(udp_buf) - 1, 0,
                               (struct sockaddr *)&source_addr, &socklen);
            if (len > 0) {
                udp_buf[len] = '\0';
                elabora_comando(udp_buf, &last_cmd_time, &motori_attivi);
            }
        }

        // 3. Failsafe: ferma i motori se non arrivano comandi per > 500 ms
        if (motori_attivi && (esp_timer_get_time() - last_cmd_time > CMD_TIMEOUT_US)) {
            muovi_motori(0.0f, 0.0f, 0);
            motori_attivi = false;
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}