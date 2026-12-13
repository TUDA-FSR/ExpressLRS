#include <cstdint>
#include <unity.h>
#include <vector>

#include "MAVLinkFrameBoundary.h"

using namespace std;

static vector<uint8_t> v2Frame(uint8_t payloadLen, bool signedFrame = false)
{
    vector<uint8_t> f = {0xFD, payloadLen, static_cast<uint8_t>(signedFrame ? 0x01 : 0x00), 0, 7, 1, 1, 0, 0, 0};
    f.insert(f.end(), payloadLen, 0xAA);
    f.insert(f.end(), 2, 0x55); // crc
    if (signedFrame)
    {
        f.insert(f.end(), 13, 0x33);
    }
    return f;
}

static vector<uint8_t> v1Frame(uint8_t payloadLen)
{
    vector<uint8_t> f = {0xFE, payloadLen, 7, 1, 1, 0};
    f.insert(f.end(), payloadLen, 0xAA);
    f.insert(f.end(), 2, 0x55);
    return f;
}

// Frames back to back: a boundary exactly after the last byte of each frame, nowhere else
static void expectBoundariesAt(MAVLinkFrameBoundary &b, const vector<uint8_t> &stream, const vector<size_t> &ends)
{
    size_t next = 0;
    for (size_t i = 0; i < stream.size(); ++i)
    {
        b.feed(stream[i]);
        const bool end = next < ends.size() && i + 1 == ends[next];
        if (end)
        {
            ++next;
        }
        TEST_ASSERT_EQUAL_MESSAGE(end, b.atBoundary(), "boundary reported at the wrong byte");
    }
    TEST_ASSERT_EQUAL(ends.size(), next);
}

void test_idle_at_start(void)
{
    MAVLinkFrameBoundary b;
    TEST_ASSERT_TRUE(b.atBoundary());
}

void test_v2_frames_back_to_back(void)
{
    MAVLinkFrameBoundary b;
    vector<uint8_t> s;
    vector<size_t> ends;
    for (uint8_t len : {9, 0, 255, 31})
    {
        const auto f = v2Frame(len);
        s.insert(s.end(), f.begin(), f.end());
        ends.push_back(s.size());
    }
    expectBoundariesAt(b, s, ends);
}

void test_signed_and_v1_frames(void)
{
    MAVLinkFrameBoundary b;
    vector<uint8_t> s;
    vector<size_t> ends;
    for (const auto &f : {v2Frame(20, true), v1Frame(9), v2Frame(3)})
    {
        s.insert(s.end(), f.begin(), f.end());
        ends.push_back(s.size());
    }
    expectBoundariesAt(b, s, ends);
}

void test_chunks_split_frames(void)
{
    // A frame split across chunks: no boundary between the chunks
    MAVLinkFrameBoundary b;
    const auto f = v2Frame(40);
    b.feed(f.data(), 1);
    TEST_ASSERT_FALSE(b.atBoundary()); // after the start byte
    b.feed(f.data() + 1, 2);
    TEST_ASSERT_FALSE(b.atBoundary()); // after the header bytes the length is known
    b.feed(f.data() + 3, f.size() - 4);
    TEST_ASSERT_FALSE(b.atBoundary()); // one byte left
    b.feed(f.data() + f.size() - 1, 1);
    TEST_ASSERT_TRUE(b.atBoundary());
}

void test_garbage_is_skipped(void)
{
    MAVLinkFrameBoundary b;
    const uint8_t garbage[] = {0x00, 0x12, 0x7F};
    b.feed(garbage, sizeof(garbage));
    TEST_ASSERT_TRUE(b.atBoundary());
    const auto f = v2Frame(5);
    b.feed(f.data(), f.size());
    TEST_ASSERT_TRUE(b.atBoundary());
}

void test_feed_to_boundary_inside_a_chunk(void)
{
    // A chunk with the end of one frame and the start of the next: the boundary is where the first one ends
    MAVLinkFrameBoundary b;
    const auto f1 = v2Frame(30), f2 = v2Frame(30);
    b.feed(f1.data(), 10);
    vector<uint8_t> chunk(f1.begin() + 10, f1.end());
    chunk.insert(chunk.end(), f2.begin(), f2.begin() + 15);
    const size_t n = b.feedToBoundary(chunk.data(), chunk.size());
    TEST_ASSERT_EQUAL(f1.size() - 10, n);
    TEST_ASSERT_TRUE(b.atBoundary());
    TEST_ASSERT_EQUAL(0, b.feedToBoundary(chunk.data() + n, chunk.size() - n));  // already between frames
    b.feed(chunk.data() + n, chunk.size() - n);
    TEST_ASSERT_FALSE(b.atBoundary());  // inside the second frame
    // No frame end in the chunk: all consumed
    TEST_ASSERT_EQUAL(5, b.feedToBoundary(f2.data() + 15, 5));
    TEST_ASSERT_FALSE(b.atBoundary());
}

void setUp() {}
void tearDown() {}

int main(int argc, char **argv)
{
    UNITY_BEGIN();
    RUN_TEST(test_idle_at_start);
    RUN_TEST(test_v2_frames_back_to_back);
    RUN_TEST(test_signed_and_v1_frames);
    RUN_TEST(test_chunks_split_frames);
    RUN_TEST(test_garbage_is_skipped);
    RUN_TEST(test_feed_to_boundary_inside_a_chunk);
    UNITY_END();

    return 0;
}
