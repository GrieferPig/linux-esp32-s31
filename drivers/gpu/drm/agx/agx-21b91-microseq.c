/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#include "agx-21b91-microseq.h"

static void put_le(u8 *dst, u64 value, unsigned int bytes)
{
    unsigned int i;
    for (i = 0; i < bytes; i++)
        dst[i] = (u8)(value >> (8 * i));
}

static void put_barrier(u8 *dst, u32 opcode,
                        const struct agx21_cp_microseq_args *a)
{
    put_le(dst, opcode, 4);
    put_le(dst + 4, a->barrier_payload, 4);
    put_le(dst + 8, a->command_word_664, 4);
    put_le(dst + 12, a->command_va, 8);
}

/* Native 0x848901c, command type 3. +56..+59 remain caller-owned. */
static void put_type25(u8 *dst, const struct agx21_cp_microseq_args *a,
                       u32 first)
{
    u64 p = a->command_va;
    put_le(dst, first ? 0x80000019U : 25U, 4);
    put_le(dst + 4, p + 0x2a0, 8);
    put_le(dst + 12, p + 0x2a8, 8);
    put_le(dst + 20, p + (first ? 0x2a8 : 0x2b0), 8);
    put_le(dst + 28, a->token_va, 8);
    put_le(dst + 36, (a->command_qword_0x2b8 || a->command_qword_0x2c0) ?
                       p + 0x2b8 : 0, 8);
    put_le(dst + 44, p + 0x2d0, 8);
    put_le(dst + 52, a->command_word_664, 4);
}

int agx21_write_cp_microseq(u8 *dst, size_t size,
                            const struct agx21_cp_microseq_args *args,
                            size_t *written)
{
    struct agx21_cp_microseq_args a;
    size_t n, o = 0;
    u8 *r;

    if (!dst || !args || !written || args->barrier_enabled > 1 ||
        args->descriptor_has_word_1104 > 1)
        return -1;
    a = *args; /* Permit args to alias dst without changing read semantics. */
    n = a.barrier_enabled ? AGX21_CP_MICROSEQ_BARRIER_SIZE :
                            AGX21_CP_MICROSEQ_NORMAL_SIZE;
    if (size < n || a.command_va > ~(u64)0 - 736 ||
        a.descriptor_aux_va > ~(u64)0 - 168)
        return -1;

    if (a.barrier_enabled) {
        put_barrier(dst, 0x9000001fU, &a);
        o += 20;
    }
    r = dst + o;
    put_le(r, 41, 4);
    put_le(r + 4, a.command_va + 28, 8);
    put_le(r + 12, a.command_va + 112, 8);
    put_le(r + 20, a.state_va, 8);
    put_le(r + 28, a.token_va, 8);
    put_le(r + 36, a.command_word_16, 4);
    put_le(r + 40, a.descriptor_vtable_280_result, 4);
    put_le(r + 44, a.descriptor_indirect_word_320_8, 4);
    put_le(r + 48, a.descriptor_word_1148, 4);
    put_le(r + 52, a.command_word_656, 4);
    put_le(r + 56, a.descriptor_has_word_1104, 4);
    put_le(r + 60, a.command_va + 508, 8);
    put_le(r + 68, (u64)a.command_word_664 << 32, 8);
    put_le(r + 76, a.command_va + 736, 8);
    put_le(r + 84, a.command_qword_4, 8);
    put_le(r + 92, a.descriptor_aux_va + 168, 8);
    o += 100;

    put_type25(dst + o, &a, 1);
    o += 60;
    put_le(dst + o, 65, 4);
    o += 4;
    if (a.barrier_enabled) {
        put_barrier(dst + o, 0x1000001fU, &a);
        o += 20;
    }
    put_type25(dst + o, &a, 0);
    o += 60;

    r = dst + o;
    put_le(r, 42, 4);
    put_le(r + 4, a.state_va, 8);
    put_le(r + 12, a.token_va, 8);
    put_le(r + 20, a.command_word_16, 4);
    put_le(r + 24, a.command_va + 508, 8);
    put_le(r + 32, 0, 4);
    put_le(r + 36, a.command_word_664, 4);
    put_le(r + 40, a.command_qword_640, 8);
    put_le(r + 48, a.command_word_648, 4);
    put_le(r + 52, 0, 4);
    /* Native context+92 + context+40 - cursor_after_76 + 76:
     * the cursor began at context+40+context+92, so this is the negative
     * offset of record 42 from the first emitted byte. */
    put_le(r + 56, (u32)(0U - (a.barrier_enabled ? 264U : 224U)), 4);
    put_le(r + 60, a.command_va + 736, 8);
    put_le(r + 68, a.command_va + 712, 8);
    o += 76;
    put_le(dst + o, 0x40000018U, 4); /* Native 0x8488ee8. */
    o += 4;
    *written = o;
    return 0;
}


int agx21_stage_cp_microseq(u8 *command, size_t command_size,
                            u8 *stream, size_t stream_size, u64 stream_va,
                            const struct agx21_cp_microseq_args *args,
                            size_t *padded_size)
{
    size_t raw, padded;
    unsigned int i;
    unsigned long c, s;

    if (!command || !stream || !args || !padded_size ||
        command_size < 0x200 || !stream_va || (stream_va & 63) ||
        args->barrier_enabled > 1)
        return -1;
    raw = args->barrier_enabled ? AGX21_CP_MICROSEQ_BARRIER_SIZE :
                                  AGX21_CP_MICROSEQ_NORMAL_SIZE;
    padded = (raw + 63) & ~(size_t)63;
    c = (unsigned long)command;
    s = (unsigned long)stream;
    if (stream_size < padded || stream_va > ~(u64)0 - padded ||
        args->descriptor_has_word_1104 > 1 ||
        args->command_va > ~(u64)0 - 736 ||
        args->descriptor_aux_va > ~(u64)0 - 168 ||
        c > ~0UL - command_size || s > ~0UL - stream_size ||
        (c < s + stream_size && s < c + command_size))
        return -1;
    /* Zero the two native caller-owned type-25 slots and round-up padding. */
    for (i = 0; i < padded; i++) stream[i] = 0;
    if (agx21_write_cp_microseq(stream, stream_size, args, &raw))
        return -1;
    for (i = 0; i < 8; i++) {
        command[0x1f0 + i] = (u8)(stream_va >> (8 * i));
        command[0x1f8 + i] = (u8)((u64)padded >> (8 * i));
    }
    *padded_size = padded;
    return 0;
}
