#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "radio.h"
#include "delay.h"
#include "timer.h"
#include "tremo_gpio.h"
#include "relay.h"

// Radio settings must match the transmitter.
// Check radio regulations before enabling RF transmission.
#define RF_FREQUENCY       433920000UL
#define LORA_BANDWIDTH     0       // 125 kHz
#define LORA_SF            7
#define LORA_CODING_RATE   1       // 4/5
#define LORA_PREAMBLE      8
#define RELAY_PIN          GPIO_PIN_4
// Active-low relay. Preload the inactive level before enabling the output.
#define RELAY_OFF_LEVEL    GPIO_LEVEL_HIGH
#define RELAY_ON_LEVEL     GPIO_LEVEL_LOW
#define RELAY_OFF_MODE     GPIO_MODE_OUTPUT_PP_HIGH

static RadioEvents_t events;
static volatile bool rx_ready = false;
static volatile bool rx_error = false;
static relay_packet_t packet;
static int16_t received_rssi = 0;
static int8_t received_snr = 0;

static void on_rx_done(uint8_t *payload, uint16_t size,
                       int16_t rssi, int8_t snr)
{
    Radio.Sleep();
    if (size != sizeof(packet)) {
        rx_error = true;
        return;
    }
    memcpy(&packet, payload, sizeof(packet));
    received_rssi = rssi;
    received_snr = snr;
    rx_ready = true;
}

static void on_rx_error(void)
{
    Radio.Sleep();
    rx_error = true;
}

static void on_rx_timeout(void)
{
    Radio.Sleep();
    rx_error = true;
}

int app_start(void)
{
    relay_command_t last = {0};
    TimerTime_t last_on = 0;
    bool closed = false;
    gpio_write(GPIOA, RELAY_PIN, RELAY_OFF_LEVEL);
    gpio_set_iomux(GPIOA, RELAY_PIN, 0);
    gpio_init(GPIOA, RELAY_PIN, RELAY_OFF_MODE);
    memset(&events, 0, sizeof(events));
    events.RxDone = on_rx_done;
    events.RxError = on_rx_error;
    events.RxTimeout = on_rx_timeout;
    Radio.Init(&events);
    Radio.SetChannel(RF_FREQUENCY);
    Radio.SetRxConfig(MODEM_LORA, LORA_BANDWIDTH, LORA_SF,
                      LORA_CODING_RATE, 0, LORA_PREAMBLE, 0,
                      false, 0, true, 0, 0, false, true);

    printf("RA-08 P2P receiver ready, relay OFF (IO4)\r\n");
    Radio.Rx(0);  // Continuous RX

    while (1) {
        Radio.IrqProcess();

        if (rx_ready) {
            rx_ready = false;
            if (accept_on(&packet, &last)) {
                last = packet.body;
                last_on = TimerGetCurrentTime();
                if (!closed) {
                    gpio_write(GPIOA, RELAY_PIN, RELAY_ON_LEVEL);
                    closed = true;
                }
                printf("Received (%u bytes): ON #%lu | RSSI=%d dBm | SNR=%d dB\r\n",
                       (unsigned)sizeof(packet), (unsigned long)last.sequence,
                       (int)received_rssi, (int)received_snr);
            }
            Radio.Rx(0);
        }
        if (rx_error) {
            rx_error = false;
            printf("RX error or timeout; restarting RX\r\n");
            Radio.Rx(0);
        }
        if (closed && TimerGetElapsedTime(last_on) >= RELAY_TIMEOUT_MS) {
            gpio_write(GPIOA, RELAY_PIN, RELAY_OFF_LEVEL);
            closed = false;
            printf("Relay OFF: link timeout\r\n");
        }
        DelayMs(10);
    }
}
