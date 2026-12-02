/* =============================================================================
 * BlueConnect.ai BCAI-RVFT - Bare-Metal RV32I Beam Telemetry Demo (main.c)
 *
 * Designed for radiation beam / HITL fault-injection campaigns on BCAI-RVFT:
 *   1. Publishes magic 0xCAFEBABE into the RMAP-polled DMEM mailbox at 0x80000000.
 *   2. Continuously executes xorshift32 LFSR write/readback sweeps across a
 *      256-word (1 KiB) ECC DMEM scratch buffer.
 *   3. Counts any software-detected SRAM miscompares in MAILBOX->sram_errors,
 *      computes a bit-serial CRC-32 in MAILBOX->golden_crc, and increments
 *      MAILBOX->heartbeat on every completed sweep.
 *
 * Pure RV32I (no M-extension multiply/divide, no libc dependencies).
 * =============================================================================
 */

#include <stdint.h>
#include <stddef.h>

#define MAILBOX_MAGIC_VALUE 0xCAFEBABEU
#define SCRATCH_WORDS       256U

typedef struct {
    volatile uint32_t magic;       /* 0x8000_0000: 0xCAFEBABE once booted */
    volatile uint32_t heartbeat;   /* 0x8000_0004: increments every full sweep */
    volatile uint32_t golden_crc;  /* 0x8000_0008: CRC-32 of last completed sweep */
    volatile uint32_t sram_errors; /* 0x8000_000C: software-detected SRAM miscompares */
    volatile uint32_t reserved[4]; /* 0x8000_0010 - 0x8000_001F */
} beam_mailbox_t;

_Static_assert(sizeof(beam_mailbox_t) == 32U, "beam_mailbox_t must occupy 32 bytes");
_Static_assert(offsetof(beam_mailbox_t, magic) == 0x00U, "magic offset mismatch");
_Static_assert(offsetof(beam_mailbox_t, heartbeat) == 0x04U, "heartbeat offset mismatch");
_Static_assert(offsetof(beam_mailbox_t, golden_crc) == 0x08U, "golden_crc offset mismatch");
_Static_assert(offsetof(beam_mailbox_t, sram_errors) == 0x0CU, "sram_errors offset mismatch");

/* Pinned at 0x8000_0000 by link.ld (.mailbox section) */
__attribute__((section(".mailbox"), used))
static beam_mailbox_t g_mailbox;

#define MAILBOX (&g_mailbox)

/* 256-word (1024-byte) DMEM integrity scratchpad */
static volatile uint32_t g_scratch_buf[SCRATCH_WORDS];

static inline uint32_t xorshift32(uint32_t state)
{
    state ^= state << 13;
    state ^= state >> 17;
    state ^= state << 5;
    return state;
}

static uint32_t crc32_update_word(uint32_t crc, uint32_t word)
{
    crc ^= word;
    for (uint32_t bit = 0U; bit < 32U; ++bit) {
        uint32_t mask = -(crc & 1U);
        crc = (crc >> 1) ^ (0xEDB88320U & mask);
    }
    return crc;
}

int main(void)
{
    /* Cold boot initializes mailbox; DCLS warm-reset rollback preserves DMEM state */
    if (MAILBOX->magic != MAILBOX_MAGIC_VALUE) {
        MAILBOX->heartbeat   = 0U;
        MAILBOX->golden_crc  = 0U;
        MAILBOX->sram_errors = 0U;
        MAILBOX->reserved[0] = 0U;
        MAILBOX->reserved[1] = 0U;
        MAILBOX->reserved[2] = 0U;
        MAILBOX->reserved[3] = 0U;
        MAILBOX->magic       = MAILBOX_MAGIC_VALUE;
    }

    uint32_t round_seed = 0x13579BDFU ^ MAILBOX->heartbeat;
    if (round_seed == 0U) {
        round_seed = 0x13579BDFU;
    }

    for (;;) {
        /* Advance round seed (ensure non-zero for xorshift32) */
        round_seed = xorshift32(round_seed);
        if (round_seed == 0U) {
            round_seed = 0x13579BDFU;
        }

        /* Pass 1: Write 256-word xorshift32 pattern across DMEM scratch buffer */
        uint32_t lfsr = round_seed;
        for (uint32_t i = 0U; i < SCRATCH_WORDS; ++i) {
            lfsr = xorshift32(lfsr);
            g_scratch_buf[i] = lfsr;
        }

        /* Pass 2: Read back, compare against regenerated LFSR, fold CRC-32 */
        lfsr = round_seed;
        uint32_t crc = 0xFFFFFFFFU;
        uint32_t round_errors = 0U;

        for (uint32_t i = 0U; i < SCRATCH_WORDS; ++i) {
            lfsr = xorshift32(lfsr);
            uint32_t observed = g_scratch_buf[i];
            if (observed != lfsr) {
                ++round_errors;
            }
            crc = crc32_update_word(crc, observed);
        }

        if (round_errors != 0U) {
            MAILBOX->sram_errors += round_errors;
        }
        MAILBOX->golden_crc = ~crc;
        MAILBOX->heartbeat  = MAILBOX->heartbeat + 1U;
    }

    return 0;
}
