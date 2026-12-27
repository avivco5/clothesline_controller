#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "crypto/cmac.h"
#include "pair_key.h"

enum { SEND_INTERVAL_MS = 5000, RELAY_TIMEOUT_MS = 3 * SEND_INTERVAL_MS };

// The ASR6601 is little-endian. Authenticate the command, boot ID and sequence together.
typedef struct {
    uint8_t command[4];
    uint8_t boot_id[8];
    uint32_t sequence;
} relay_command_t;

typedef struct {
    relay_command_t body;
    uint8_t tag[AES_CMAC_DIGEST_LENGTH];
} relay_packet_t;

static const uint8_t relay_on[4] = {'R', '1', 'O', 'N'};

static inline bool make_tag(const relay_command_t *body, uint8_t *tag)
{
    AES_CMAC_CTX ctx;
    AES_CMAC_Init(&ctx);
    AES_CMAC_SetKey(&ctx, pair_key);
    AES_CMAC_Update(&ctx, (const uint8_t *)body, sizeof(*body));
    AES_CMAC_Final(tag, &ctx);
    return aes_close() == AESSuccess;
}

static inline bool accept_on(const relay_packet_t *packet, const relay_command_t *last)
{
    const relay_command_t *body = &packet->body;
    if (memcmp(body->command, relay_on, sizeof(relay_on)) != 0 || !body->sequence)
        return false;
    if (memcmp(last->boot_id, body->boot_id, sizeof(body->boot_id)) == 0 &&
        body->sequence <= last->sequence)
        return false;

    uint8_t expected[AES_CMAC_DIGEST_LENGTH] = {0};
    if (!make_tag(body, expected)) return false;
    uint8_t difference = 0;
    for (unsigned i = 0; i < sizeof(expected); ++i)
        difference |= expected[i] ^ packet->tag[i];
    return difference == 0;
}
