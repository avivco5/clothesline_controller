#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "radio.h"
#include "timer.h"
#include "delay.h"
#include "tremo_rcc.h"
#include "rng.h"
#include "relay.h"

// Radio settings must match the receiver.
// Check radio regulations before enabling RF transmission.
#define RF_FREQUENCY       433920000UL
#define TX_POWER_DBM       10
#define LORA_BANDWIDTH     0       // 125 kHz
#define LORA_SF            7
#define LORA_CODING_RATE   1       // 4/5
#define LORA_PREAMBLE      8
#define TX_TIMEOUT_MS      3000

static RadioEvents_t events;
static volatile bool tx_done = false;
static volatile bool tx_timeout = false;

static void on_tx_done(void)
{
    Radio.Sleep();
    tx_done = true;
}

static void on_tx_timeout(void)
{
    Radio.Sleep();
    tx_timeout = true;
}

int app_start(void)
{
    bool busy = false;
    relay_packet_t packet = {0};
    memcpy(packet.body.command, relay_on, sizeof(relay_on));
    rcc_enable_peripheral_clk(RCC_PERIPHERAL_RNGC, true);
    rng_init(0x0f, 0xff);
    rng_get_rand(packet.body.boot_id, sizeof(packet.body.boot_id));
    rng_close();

    memset(&events, 0, sizeof(events));
    events.TxDone = on_tx_done;
    events.TxTimeout = on_tx_timeout;
    Radio.Init(&events);
    Radio.SetChannel(RF_FREQUENCY);
    Radio.SetTxConfig(MODEM_LORA, TX_POWER_DBM, 0, LORA_BANDWIDTH,
                      LORA_SF, LORA_CODING_RATE, LORA_PREAMBLE,
                      false, true, 0, 0, false, TX_TIMEOUT_MS);

    printf("RA-08 P2P transmitter ready\r\n");
    TimerTime_t last_send = TimerGetCurrentTime() - SEND_INTERVAL_MS;

    while (1) {
        Radio.IrqProcess();

        if (tx_done) {
            tx_done = false;
            busy = false;
            printf("TX done\r\n");
        }
        if (tx_timeout) {
            tx_timeout = false;
            busy = false;
            printf("TX timeout\r\n");
        }

        if (!busy && TimerGetElapsedTime(last_send) >= SEND_INTERVAL_MS) {
            last_send = TimerGetCurrentTime();
            ++packet.body.sequence;
            if (make_tag(&packet.body, packet.tag)) {
                printf("Sending: ON #%lu\r\n", (unsigned long)packet.body.sequence);
                busy = true;
                Radio.Send((uint8_t *)&packet, sizeof(packet));
            } else {
                printf("Command authentication failed\r\n");
            }
        }
        DelayMs(10);
    }
}
