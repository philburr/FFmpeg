/*
 * Copyright (c) 2025 Paul B Mahol
 *
 * This file is part of Librempeg
 *
 * Librempeg is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 3 of the License, or
 * (at your option) any later version.
 *
 * Librempeg is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with Librempeg; if not, write to the Free Software Foundation, Inc.,
 * 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA.
 */

/**
 * @file
 * AC-4 audio parser
 *
 * Splits sync frames into one packet per frame and determines the duration of each.
 */

#include "libavutil/intreadwrite.h"
#include "libavutil/mem_internal.h"
#include "libavutil/rational.h"
#include "ac4dec_data.h"
#include "get_bits.h"
#include "parser.h"
#include "parser_internal.h"

static int variable_bits(GetBitContext *gb, int bits)
{
    int value = 0;
    int read_more;

    do {
        value += get_bits(gb, bits);
        read_more = get_bits1(gb);
        if (read_more) {
            value <<= bits;
            value += 1 << bits;
        }
    } while (read_more);

    return value;
}

#define AC4_SYNC_HEADER_MAX 7

typedef struct AC4ParseContext {
    ParseContext pc;
    int remaining;  ///< bytes of the current sync frame not yet seen, 0 at a frame start
} AC4ParseContext;

/**
 * Size of the AC-4 sync frame (ETSI TS 103 190-1 Annex G) starting at buf, including
 * its header and CRC: 0 if buf doesn't start with a sync word, -1 if more bytes are
 * needed to tell.
 */
static int ac4_sync_frame_size(const uint8_t *buf, int size)
{
    int sync, frame_size;

    if (size < 2)
        return -1;
    sync = AV_RB16(buf);
    if (sync != 0xAC40 && sync != 0xAC41)
        return 0;
    if (size < 4)
        return -1;
    frame_size = AV_RB16(buf + 2);
    if (frame_size == 0xFFFF) {
        if (size < AC4_SYNC_HEADER_MAX)
            return -1;
        frame_size = 7 + AV_RB24(buf + 4);
    } else {
        frame_size += 4;
    }
    return frame_size + (sync == 0xAC41 ? 2 : 0);
}

/**
 * Find where the current frame ends in buf, as ff_combine_frame() expects. Sync frames
 * are split on their declared sizes, so a PES packet carrying several frames (common at
 * fractional frame rates) yields one packet per frame. Input without sync words (raw
 * frames, e.g. from MP4) is passed through as it arrives.
 */
static int ac4_find_frame_end(AC4ParseContext *ac, const uint8_t *buf, int buf_size)
{
    ParseContext *pc = &ac->pc;
    uint8_t hdr[AC4_SYNC_HEADER_MAX];
    int have, frame_size, left;

    if (ac->remaining > 0) {
        if (ac->remaining <= buf_size) {
            int next = ac->remaining;
            ac->remaining = 0;
            return next;
        }
        ac->remaining -= buf_size;
        return END_NOT_FOUND;
    }

    /* At a frame start: the header may be split between the buffered bytes and buf. */
    have = FFMIN(pc->index, AC4_SYNC_HEADER_MAX);
    memcpy(hdr, pc->buffer, have);
    memcpy(hdr + have, buf, FFMIN(AC4_SYNC_HEADER_MAX - have, buf_size));
    frame_size = ac4_sync_frame_size(hdr, have + FFMIN(AC4_SYNC_HEADER_MAX - have, buf_size));
    if (frame_size < 0)
        return END_NOT_FOUND;
    if (frame_size == 0)
        return buf_size;

    left = frame_size - pc->index;
    if (left <= buf_size)
        return left;
    ac->remaining = left - buf_size;
    return END_NOT_FOUND;
}

static int ac4_parse(AVCodecParserContext *s1, AVCodecContext *avctx,
                     const uint8_t **poutbuf, int *poutbuf_size,
                     const uint8_t *buf, int buf_size)
{
    AC4ParseContext *ac = s1->priv_data;
    int version, frame_rate_index, ret, fs_index, next, toc_offset = 0;
    AVRational resampling_ratio;
    GetBitContext gbc, *gb = &gbc;

    if (s1->flags & PARSER_FLAG_COMPLETE_FRAMES) {
        next = buf_size;
    } else {
        next = ac4_find_frame_end(ac, buf, buf_size);
        if (ff_combine_frame(&ac->pc, next, &buf, &buf_size) < 0) {
            *poutbuf      = NULL;
            *poutbuf_size = 0;
            return buf_size;
        }
    }

    *poutbuf      = buf;
    *poutbuf_size = buf_size;

    /* Packet analysis: skip the sync header, if any, to reach the TOC. */
    if (buf_size >= 4 && (AV_RB16(buf) == 0xAC40 || AV_RB16(buf) == 0xAC41))
        toc_offset = AV_RB16(buf + 2) == 0xFFFF ? 7 : 4;
    if (buf_size - toc_offset < 3)
        return next;

    ret = init_get_bits8(gb, buf + toc_offset, buf_size - toc_offset);
    if (ret < 0)
        return next;

    version = get_bits(gb, 2);
    if (version == 3)
        version += variable_bits(gb, 2);
    get_bits(gb, 10);

    if (get_bits1(gb)) {
        int nb_wait_frames = get_bits(gb, 3);

        if (nb_wait_frames > 0)
            skip_bits(gb, 2);
    }

    fs_index = get_bits1(gb);
    frame_rate_index = get_bits(gb, 4);
    resampling_ratio = resampling_ratios[frame_rate_index];
    s1->key_frame = get_bits1(gb);

    /* The decoder outputs at the external rate (48 kHz, or 44.1 kHz with frame_rate_index
     * 13): frame_len_base * resampling ratio samples per frame, e.g. 1920 at 25 fps and
     * 1601.6 (rounded) at 29.97 fps. */
    avctx->sample_rate = fs_index ? 48000 : 44100;
    s1->duration = av_rescale_rnd(frame_len_base_48khz[frame_rate_index],
                                  resampling_ratio.num, resampling_ratio.den, AV_ROUND_NEAR_INF);

    return next;
}

const FFCodecParser ff_ac4_parser = {
    PARSER_CODEC_LIST(AV_CODEC_ID_AC4),
    .priv_data_size = sizeof(AC4ParseContext),
    .parse          = ac4_parse,
    .close          = ff_parse_close,
};
