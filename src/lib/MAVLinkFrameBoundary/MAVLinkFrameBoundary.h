#pragma once

#include <stddef.h>
#include <stdint.h>

/**
 * Follows MAVLink frames in a raw byte stream, so that the TX can insert a message of its own (RADIO_STATUS)
 * between two frames of the stream it forwards. The downlink arrives in chunks that do not end on frame
 * boundaries; writing a message after any chunk would land inside a frame and corrupt both.
 *
 * feedToBoundary() finds the end of a frame inside a chunk, so the message goes in there instead of waiting for a
 * chunk that happens to end between frames (on a busy downlink that can take seconds).
 *
 * Bytes outside a frame (anything but a start byte while idle) are skipped, so the tracker finds the frames
 * again after corruption.
 */
class MAVLinkFrameBoundary
{
public:
    void feed(const uint8_t *data, size_t len)
    {
        for (size_t i = 0; i < len; ++i)
        {
            feed(data[i]);
        }
    }

    void feed(uint8_t b)
    {
        if (remaining)
        {
            --remaining;
            return;
        }
        if (headerLen == 0)
        {
            if (b == STX_V1 || b == STX_V2)
            {
                header[headerLen++] = b;
            }
            return;
        }
        header[headerLen++] = b;
        if (header[0] == STX_V1 && headerLen == 2)
        {
            // stx, len, seq, sysid, compid, msgid, payload, crc16
            remaining = 6 + header[1] + 2 - 2;
            headerLen = 0;
        }
        else if (header[0] == STX_V2 && headerLen == 3)
        {
            // stx, len, incompat flags, compat flags, seq, sysid, compid, msgid[3], payload, crc16, signature
            const bool signedFrame = header[2] & INCOMPAT_SIGNED;
            remaining = 10 + header[1] + 2 + (signedFrame ? SIGNATURE_LEN : 0) - 3;
            headerLen = 0;
        }
    }

    /// Feed bytes up to the end of the current frame, and none if there is no frame in progress. Returns how many
    /// were consumed: write those, then the message, then the rest.
    size_t feedToBoundary(const uint8_t *data, size_t len)
    {
        size_t i = 0;
        while (i < len && !atBoundary())
        {
            feed(data[i++]);
        }
        return i;
    }

    /// True between frames: a message written now does not split one.
    bool atBoundary() const { return remaining == 0 && headerLen == 0; }

    void reset()
    {
        remaining = 0;
        headerLen = 0;
    }

private:
    static constexpr uint8_t STX_V1 = 0xFE;
    static constexpr uint8_t STX_V2 = 0xFD;
    static constexpr uint8_t INCOMPAT_SIGNED = 0x01;
    static constexpr uint16_t SIGNATURE_LEN = 13;

    uint16_t remaining = 0; // bytes left of the current frame after its header bytes
    uint8_t header[3] = {};
    uint8_t headerLen = 0;  // header bytes collected so far, 0 while idle
};
