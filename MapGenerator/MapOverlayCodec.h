#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

namespace MapOverlayCodec
{
using std::size_t;
using std::uint8_t;
using std::uint16_t;

// Westwood LCW format 80 (OverlayPack / OverlayDataPack), one 8192-byte block.
// Port of MapGenerator\Tools\CheckTerrain.py:lcw.
// ---------------------------------------------------------------------------
inline bool DecodeLcw80Block(const uint8_t* data, size_t size, std::vector<uint8_t>& out)
{
    out.clear();
    size_t pos = 0;
    auto word = [&](uint16_t& value) -> bool {
        if (pos + 2 > size)
            return false;
        value = static_cast<uint16_t>(data[pos] | (data[pos + 1] << 8));
        pos += 2;
        return true;
    };
    auto copy = [&](size_t offset, size_t count) -> bool {
        if (offset >= out.size())
            return false;
        for (size_t i = 0; i < count; ++i)
            out.push_back(out[offset + i]);
        return true;
    };
    while (pos < size)
    {
        const uint8_t code = data[pos++];
        if (code == 128)
            return true;
        if (code < 128)
        {
            if (pos >= size)
                return false;
            const size_t offset = out.size() - (((static_cast<size_t>(code) & 15) << 8) + data[pos]);
            ++pos;
            if (!copy(offset, (code >> 4) + 3))
                return false;
        }
        else if (code < 192)
        {
            const size_t count = code & 63;
            if (pos + count > size)
                return false;
            out.insert(out.end(), data + pos, data + pos + count);
            pos += count;
        }
        else if (code == 254)
        {
            uint16_t count = 0;
            if (!word(count) || pos >= size)
                return false;
            out.insert(out.end(), count, data[pos]);
            ++pos;
        }
        else
        {
            uint16_t count = 0;
            if (code == 255)
            {
                if (!word(count))
                    return false;
            }
            else
            {
                count = static_cast<uint16_t>((code & 63) + 3);
            }
            uint16_t offset = 0;
            if (!word(offset))
                return false;
            if (!copy(offset, count))
                return false;
        }
        if (out.size() > 8192)
            return false;
    }
    return false;
}

// A 512x512 packed plane: [u16 compressedLen][u16 unpackedLen] blocks.
inline bool DecodeOverlayPlane(const std::vector<uint8_t>& packed, std::vector<uint8_t>& out)
{
    out.clear();
    size_t pos = 0;
    while (pos < packed.size())
    {
        if (pos + 4 > packed.size())
            return false;
        const uint16_t compressed = static_cast<uint16_t>(packed[pos] | (packed[pos + 1] << 8));
        const uint16_t expected = static_cast<uint16_t>(packed[pos + 2] | (packed[pos + 3] << 8));
        pos += 4;
        if (compressed == 0 || pos + compressed > packed.size())
            return false;
        std::vector<uint8_t> block;
        if (!DecodeLcw80Block(packed.data() + pos, compressed, block))
            return false;
        if (block.size() != expected)
            return false;
        out.insert(out.end(), block.begin(), block.end());
        pos += compressed;
    }
    return true;
}
}
