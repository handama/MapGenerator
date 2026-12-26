#pragma once
#include <algorithm>
#include <cstdint>
#include <cstring>
#include <vector>

namespace MapLzoCodec
{
inline void PutU16(std::vector<uint8_t>& v, unsigned value)
{
    v.push_back(static_cast<uint8_t>(value & 0xFF));
    v.push_back(static_cast<uint8_t>((value >> 8) & 0xFF));
}

// ---- format 5: one IsoMapPack5 section (see the file header) --------------
//
// The pack is a real LZO1X-1 stream. These macros, Lzo1xDoCompress and
// Lzo1xCompress are a faithful port of LZO 2.03's src/lzo1x_1.c and
// src/lzo1x_c.c (== minilzo's lzo1x_1_compress), with the library's external
// dependencies (lzo_init, lzo_uint, lzo_bytep, LZO_E_* ...) replaced by the
// plain types this file already uses. The output format is untouched: matches
// are coded as M1/M2/M3/M4 and the stream ends with the 0x11 0x00 0x00 marker
// (M4_MARKER | 1), exactly as the standard encoder writes it, so any
// lzo1x_decompress - the game's included - decodes it.

#define LZO_D_BITS          14
#define LZO_D_SIZE          (1u << LZO_D_BITS)
#define LZO_D_MASK          (LZO_D_SIZE - 1)
#define LZO_D_HIGH          ((LZO_D_MASK >> 1) + 1)
#define LZO_M2_MAX_LEN      8
#define LZO_M2_MAX_OFFSET   0x0800
#define LZO_M3_MAX_OFFSET   0x4000
#define LZO_M4_MAX_OFFSET   0xbfff
#define LZO_M3_MARKER       32
#define LZO_M4_MARKER       16
#define LZO_DM(v)           ((unsigned)((v) & LZO_D_MASK))
#define LZO_DMUL(a,b)       ((unsigned)((a) * (b)))
#define LZO_DX2(p,s1,s2)    (((((unsigned)((p)[2]) << (s2)) ^ (p)[1]) << (s1)) ^ (p)[0])
#define LZO_DX3(p,s1,s2,s3) ((LZO_DX2((p) + 1, s2, s3) << (s1)) ^ (p)[0])
#define LZO_D_INDEX1(d,p)   d = LZO_DM(LZO_DMUL(0x21, LZO_DX3(p,5,5,6)) >> 5)
#define LZO_D_INDEX2(d,p)   d = (d & (LZO_D_MASK & 0x7ff)) ^ (LZO_D_HIGH | 0x1f)
#define LZO_PDIFF(a,b)      ((unsigned)((a) - (b)))

// Writes matches and stores trailing literals into the dictionary, then
// returns the number of bytes at the end of the input still left to emit.
inline unsigned Lzo1xDoCompress(const uint8_t* in, unsigned in_len, uint8_t* out,
                         unsigned* out_len, const uint8_t** dict)
{
    uint8_t* op = out;
    const uint8_t* ip = in;
    const uint8_t* ii = ip;
    const uint8_t* const in_end = in + in_len;
    const uint8_t* const ip_end = in + in_len - LZO_M2_MAX_LEN - 5;

    ip += 4;
    for (;;)
    {
        const uint8_t* m_pos;
        unsigned m_off = 0;
        unsigned m_len;
        unsigned dindex;

        LZO_D_INDEX1(dindex, ip);
        m_pos = dict[dindex];
        if (m_pos == nullptr || m_pos >= ip || (m_off = LZO_PDIFF(ip, m_pos)) > LZO_M4_MAX_OFFSET)
            goto literal;
        if (m_off <= LZO_M2_MAX_OFFSET || m_pos[3] == ip[3])
            goto try_match;
        LZO_D_INDEX2(dindex, ip);
        m_pos = dict[dindex];
        if (m_pos == nullptr || m_pos >= ip || (m_off = LZO_PDIFF(ip, m_pos)) > LZO_M4_MAX_OFFSET)
            goto literal;
        if (m_off <= LZO_M2_MAX_OFFSET || m_pos[3] == ip[3])
            goto try_match;
        goto literal;

    try_match:
        if (m_pos[0] != ip[0] || m_pos[1] != ip[1])
        {
        }
        else if (m_pos[2] == ip[2])
        {
            goto match;
        }

    literal:
        dict[dindex] = ip;
        ++ip;
        if (ip >= ip_end)
            break;
        continue;

    match:
        dict[dindex] = ip;
        if (LZO_PDIFF(ip, ii) > 0)
        {
            unsigned t = LZO_PDIFF(ip, ii);
            if (t <= 3)
                op[-2] |= static_cast<uint8_t>(t);
            else if (t <= 18)
                *op++ = static_cast<uint8_t>(t - 3);
            else
            {
                unsigned tt = t - 18;
                *op++ = 0;
                while (tt > 255)
                {
                    tt -= 255;
                    *op++ = 0;
                }
                *op++ = static_cast<uint8_t>(tt);
            }
            do *op++ = *ii++; while (--t > 0);
        }
        ip += 3;
        if (m_pos[3] != *ip++ || m_pos[4] != *ip++ || m_pos[5] != *ip++ ||
            m_pos[6] != *ip++ || m_pos[7] != *ip++ || m_pos[8] != *ip++)
        {
            --ip;
            m_len = LZO_PDIFF(ip, ii);
            if (m_off <= LZO_M2_MAX_OFFSET)
            {
                m_off -= 1;
                *op++ = static_cast<uint8_t>(((m_len - 1) << 5) | ((m_off & 7) << 2));
                *op++ = static_cast<uint8_t>(m_off >> 3);
            }
            else if (m_off <= LZO_M3_MAX_OFFSET)
            {
                m_off -= 1;
                *op++ = static_cast<uint8_t>(LZO_M3_MARKER | (m_len - 2));
                goto m3_m4_offset;
            }
            else
            {
                m_off -= 0x4000;
                *op++ = static_cast<uint8_t>(LZO_M4_MARKER | ((m_off & 0x4000) >> 11) | (m_len - 2));
                goto m3_m4_offset;
            }
        }
        else
        {
            // Declared without initialisers: the goto m3_m4_offset above jumps
            // into this scope, and MSVC rejects jumping over an initialisation.
            const uint8_t* end;
            const uint8_t* m;
            end = in_end;
            m = m_pos + LZO_M2_MAX_LEN + 1;
            while (ip < end && *m == *ip)
            {
                m++;
                ip++;
            }
            m_len = LZO_PDIFF(ip, ii);
            if (m_off <= LZO_M3_MAX_OFFSET)
            {
                m_off -= 1;
                if (m_len <= 33)
                    *op++ = static_cast<uint8_t>(LZO_M3_MARKER | (m_len - 2));
                else
                {
                    m_len -= 33;
                    *op++ = LZO_M3_MARKER | 0;
                    goto m3_m4_len;
                }
            }
            else
            {
                m_off -= 0x4000;
                if (m_len <= 9)
                    *op++ = static_cast<uint8_t>(LZO_M4_MARKER | ((m_off & 0x4000) >> 11) | (m_len - 2));
                else
                {
                    m_len -= 9;
                    *op++ = static_cast<uint8_t>(LZO_M4_MARKER | ((m_off & 0x4000) >> 11));
                m3_m4_len:
                    while (m_len > 255)
                    {
                        m_len -= 255;
                        *op++ = 0;
                    }
                    *op++ = static_cast<uint8_t>(m_len);
                }
            }
        m3_m4_offset:
            *op++ = static_cast<uint8_t>((m_off & 63) << 2);
            *op++ = static_cast<uint8_t>(m_off >> 6);
        }
        ii = ip;
        if (ip >= ip_end)
            break;
    }

    *out_len = LZO_PDIFF(op, out);
    return LZO_PDIFF(in_end, ii);
}

// Public entry point: returns the compressed size. `out` must be able to hold
// inLen + inLen / 16 + 64 + 3 bytes, and the result always ends in the LZO1X
// end marker 0x11 0x00 0x00. The dictionary lives on the stack - the generator
// is single threaded - and is zeroed so every empty bucket reads as "no match".
inline unsigned Lzo1xCompress(const uint8_t* in, size_t inLen, uint8_t* out)
{
    const uint8_t* dict[LZO_D_SIZE];
    std::memset(dict, 0, sizeof(dict));

    uint8_t* op = out;
    unsigned op_len = 0;
    unsigned t;

    if (inLen <= LZO_M2_MAX_LEN + 5)
    {
        t = static_cast<unsigned>(inLen);
    }
    else
    {
        t = Lzo1xDoCompress(in, static_cast<unsigned>(inLen), op, &op_len, dict);
        op += op_len;
    }

    if (t > 0)
    {
        const uint8_t* ii = in + inLen - t;
        if (op == out && t <= 238)
            *op++ = static_cast<uint8_t>(17 + t);
        else if (t <= 3)
            op[-2] |= static_cast<uint8_t>(t);
        else if (t <= 18)
            *op++ = static_cast<uint8_t>(t - 3);
        else
        {
            unsigned tt = t - 18;
            *op++ = 0;
            while (tt > 255)
            {
                tt -= 255;
                *op++ = 0;
            }
            *op++ = static_cast<uint8_t>(tt);
        }
        do *op++ = *ii++; while (--t > 0);
    }

    *op++ = LZO_M4_MARKER | 1;      // the LZO1X end-of-stream marker: 0x11
    *op++ = 0;
    *op++ = 0;
    return static_cast<unsigned>(op - out);
}

#undef LZO_D_BITS
#undef LZO_D_SIZE
#undef LZO_D_MASK
#undef LZO_D_HIGH
#undef LZO_M2_MAX_LEN
#undef LZO_M2_MAX_OFFSET
#undef LZO_M3_MAX_OFFSET
#undef LZO_M4_MAX_OFFSET
#undef LZO_M3_MARKER
#undef LZO_M4_MARKER
#undef LZO_DM
#undef LZO_DMUL
#undef LZO_DX2
#undef LZO_DX3
#undef LZO_D_INDEX1
#undef LZO_D_INDEX2
#undef LZO_PDIFF

// IsoMapPack5 and PreviewPack use the same framed LZO blocks.
inline std::vector<uint8_t> PackLzoBlocks(const std::vector<uint8_t>& data)
{
    constexpr size_t blockSize = 8192;
    std::vector<uint8_t> out;
    std::vector<uint8_t> payload(blockSize + blockSize / 16 + 64 + 3);
    for (size_t offset = 0; offset < data.size(); offset += blockSize)
    {
        const size_t size = (std::min)(blockSize, data.size() - offset);
        const unsigned compressed = Lzo1xCompress(data.data() + offset, size, payload.data());

        PutU16(out, compressed);                          // size_in
        PutU16(out, static_cast<unsigned>(size));         // size_out
        out.insert(out.end(), payload.begin(), payload.begin() + compressed);
    }
    return out;
}
}
