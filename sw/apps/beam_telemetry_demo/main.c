/* =============================================================================
 * BlueConnect.ai BCAI-RVFT - Bare-Metal RV32I Beam Telemetry Demo (main.c)
 *
 * Designed for radiation beam / HITL fault-injection campaigns on BCAI-RVFT:
 *   1. Inspects hardware rvft_supervisor.status.boot_cause and cold-reset-only
 *      checkpoint CSRs (mission_chkpt_0 = committed seq_id, mission_chkpt_1 =
 *      salted CRC-32) alongside MAILBOX->magic at 0x8000_0000:
 *      - Cold / RMAP boot: initializes mailbox & commits checkpoint seq_id = 0.
 *      - DCLS warm-reset recovery: validates checkpoint CRC (with torn-write
 *        guard), preserves prior sweep state without repeating committed
 *        sequence IDs, increments MAILBOX->recovery_count, and resumes cleanly.
 *   2. Continuously executes xorshift32 LFSR write/readback sweeps across a
 *      256-word (1 KiB) ECC DMEM scratch buffer, advancing heartbeat
 *      monotonically and committing each completed sweep to mission_chkpt_0/1.
 *
 * Pure RV32I (no M-extension multiply/divide, no libc dependencies).
 * =============================================================================
 */

#include <stdint.h>
#include <stddef.h>
#include "rvft_supervisor_regs.h"

#define MAILBOX_MAGIC_VALUE 0xCAFEBABEU
#define CHKPT_CRC_SALT      0x42434149U /* "BCAI": prevents (0, 0) cold state matching */
#define SCRATCH_WORDS       256U

#define RVFT_SUP_BASE       0xF0000000UL
#define RVFT_SUP            ((volatile struct rvft_supervisor *)RVFT_SUP_BASE)

typedef struct {
    volatile uint32_t magic;          /* 0x8000_0000: 0xCAFEBABE once booted */
    volatile uint32_t heartbeat;      /* 0x8000_0004: monotonic committed sweep count */
    volatile uint32_t golden_crc;     /* 0x8000_0008: CRC-32 of last completed sweep */
    volatile uint32_t sram_errors;    /* 0x8000_000C: software-detected SRAM miscompares */
    volatile uint32_t recovery_count; /* 0x8000_0010: idempotent DCLS warm-reset recoveries */
    volatile uint32_t reserved[3];    /* 0x8000_0014 - 0x8000_001F */
} beam_mailbox_t;

_Static_assert(sizeof(beam_mailbox_t) == 32U, "beam_mailbox_t must occupy 32 bytes");
_Static_assert(offsetof(beam_mailbox_t, magic) == 0x00U, "magic offset mismatch");
_Static_assert(offsetof(beam_mailbox_t, heartbeat) == 0x04U, "heartbeat offset mismatch");
_Static_assert(offsetof(beam_mailbox_t, golden_crc) == 0x08U, "golden_crc offset mismatch");
_Static_assert(offsetof(beam_mailbox_t, sram_errors) == 0x0CU, "sram_errors offset mismatch");
_Static_assert(offsetof(beam_mailbox_t, recovery_count) == 0x10U, "recovery_count offset mismatch");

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

static uint32_t compute_chkpt_crc(uint32_t seq_id)
{
    return ~crc32_update_word(0xFFFFFFFFU ^ CHKPT_CRC_SALT, seq_id);
}

static void commit_checkpoint(uint32_t seq_id)
{
    RVFT_SUP->mission_chkpt_0 = seq_id;
    RVFT_SUP->mission_chkpt_1 = compute_chkpt_crc(seq_id);
}

int main(void)
{
    uint32_t sup_status      = RVFT_SUP->status;
    uint32_t is_warm_dcls    = (sup_status & RVFT_SUPERVISOR_STATUS_BOOT_CAUSE) != 0U;
    uint32_t chkpt_seq       = RVFT_SUP->mission_chkpt_0;
    uint32_t chkpt_crc       = RVFT_SUP->mission_chkpt_1;
    uint32_t committed_seq   = 0U;
    uint32_t chkpt_valid     = 0U;

    if (chkpt_crc == compute_chkpt_crc(chkpt_seq)) {
        committed_seq = chkpt_seq;
        chkpt_valid   = 1U;
    } else if ((chkpt_seq > 0U) && (chkpt_crc == compute_chkpt_crc(chkpt_seq - 1U))) {
        /* Torn-write guard: DCLS glitch struck between mission_chkpt_0 and mission_chkpt_1 writes */
        committed_seq = chkpt_seq - 1U;
        chkpt_valid   = 1U;
    }

    if (is_warm_dcls && chkpt_valid && (MAILBOX->magic == MAILBOX_MAGIC_VALUE)) {
        /* Idempotent DCLS warm-reset recovery: resume strictly after committed_seq */
        MAILBOX->heartbeat      = committed_seq;
        MAILBOX->recovery_count = MAILBOX->recovery_count + 1U;
        commit_checkpoint(committed_seq);
    } else if ((!is_warm_dcls) || (MAILBOX->magic != MAILBOX_MAGIC_VALUE) || (!chkpt_valid)) {
        /* Cold boot or RMAP upload: initialize mailbox and hardware checkpoint to seq 0 */
        committed_seq           = 0U;
        MAILBOX->heartbeat      = 0U;
        MAILBOX->golden_crc     = 0U;
        MAILBOX->sram_errors    = 0U;
        MAILBOX->recovery_count = 0U;
        MAILBOX->reserved[0]    = 0U;
        MAILBOX->reserved[1]    = 0U;
        MAILBOX->reserved[2]    = 0U;
        commit_checkpoint(0U);
        MAILBOX->magic          = MAILBOX_MAGIC_VALUE;
    }

    uint32_t round_seed = 0x13579BDFU ^ committed_seq;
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

        /* Advance monotonic sequence ID and commit cold-reset-only hardware checkpoint */
        committed_seq      = committed_seq + 1U;
        MAILBOX->heartbeat = committed_seq;
        commit_checkpoint(committed_seq);
    }

    return 0;
}
