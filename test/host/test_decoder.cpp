// Host tests for the edge decoder. Drives the real FineOffsetStore::intr_cb() with a fake micros() clock.
#include <algorithm>
#include <atomic>
#include <bitset>
#include <cstdio>
#include <optional>
#include <vector>
#define protected public
#define private public
#include "esphome/components/fineoffset/fineoffset.h"
#undef protected
#undef private

namespace esphome {
uint32_t g_fake_ms = 0;
uint32_t g_fake_us = 0;
}  // namespace esphome
using namespace esphome;
using namespace esphome::fineoffset;

static int failures = 0;
#define CHECK(cond) \
    do { \
        if (!(cond)) { \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            failures++; \
        } \
    } while (0)

static constexpr int PACKETS = 50;
static constexpr uint32_t HI_US = 500;   // a 1 bit
static constexpr uint32_t LO_US = 1500;  // a 0 bit
static constexpr uint32_t BIT_GAP_US = 1000;
static constexpr uint32_t PACKET_GAP_US = 60000;

struct Edge {
    uint32_t at_us;
    int hub;
};

// The reading carried by packet `n`; it varies so that a stale or mixed-up packet is noticed.
static int16_t temperature_of(uint8_t id, int n) { return static_cast<int16_t>(id + n); }
static uint8_t humidity_of(uint8_t id, int n) { return static_cast<uint8_t>((id + n) % 100); }

// Edge timestamps for PACKETS transmissions from sensor `id`, beginning at `start_us`.
static std::vector<Edge> waveform(int hub, uint8_t id, uint32_t start_us) {
    std::vector<Edge> edges;
    uint32_t t = start_us;
    auto pulse = [&](uint32_t width, uint32_t gap) {
        edges.push_back({t, hub});
        t += width;
        edges.push_back({t, hub});
        t += gap;
    };

    pulse(HI_US, PACKET_GAP_US);  // gets the decoder out of packet_state 0
    for (int n = 0; n < PACKETS; n++) {
        const int16_t temp = temperature_of(id, n);
        byte p[6] = {0xFF,
                     static_cast<byte>(0x40 | (id >> 4)),
                     static_cast<byte>(((id & 0x0F) << 4) | ((temp >> 8) & 0x07)),
                     static_cast<byte>(temp & 0xFF),
                     humidity_of(id, n),
                     0};
        p[5] = FineOffsetState::crc8ish(p + 1, 4);
        for (int i = 0; i < 48; i++) {
            const bool one = (p[i / 8] & (0x80 >> (i % 8))) != 0;
            pulse(one ? HI_US : LO_US, i == 47 ? PACKET_GAP_US : BIT_GAP_US);
        }
    }
    pulse(HI_US, PACKET_GAP_US);  // the filter handles pulses late, so push the last one through
    return edges;
}

// Send one edge to a hub's ISR, run the main-loop side, and check any packet that came out.
static void feed(FineOffsetComponent& hub, uint8_t id, uint32_t at_us, int& received) {
    g_fake_us = at_us;
    FineOffsetStore::intr_cb(&hub.store_);
    if (!hub.store_.ready())
        return;
    hub.store_.record_state();
    const auto& st = hub.store_;
    const FineOffsetState& s =
        st.states_[(st.states_head_ + config::MAX_RECENT_STATES - 1) % config::MAX_RECENT_STATES];
    CHECK(s.valid && s.plausible);
    CHECK(s.sensor_id == id);
    CHECK(s.temperature == temperature_of(id, received));
    CHECK(s.humidity == humidity_of(id, received));
    // Only a good packet from this hub's sensor counts as decoded.
    if (s.valid && s.sensor_id == id)
        received++;
}

static void check_totals(const FineOffsetComponent& hub, int received) {
    CHECK(received == PACKETS);
    CHECK(hub.store_.cycles_.load() == PACKETS);
    CHECK(hub.store_.bad_count_.load() == 0);
}

int main() {
    printf("1. initial decoder state\n");
    {
        FineOffsetComponent hub;
        const auto& d = hub.store_.decoder_;
        for (uint32_t t : d.edge_timestamps)
            CHECK(t == 0);
        CHECK(d.skip);
        CHECK(d.flags == 0x00);
        CHECK(!d.accept);
        CHECK(d.packet_state == 0);
        for (byte b : d.packet)
            CHECK(b == 0);
        CHECK(!d.valid);
        CHECK(d.sampling_state == 0);
        CHECK(d.packet_no == 0);
        CHECK(d.bit_no == 0);
        CHECK(d.history == 0x01);
    }

    printf("2. one receiver decodes a clean stream\n");
    {
        FineOffsetComponent hub;
        int received = 0;
        for (const Edge& e : waveform(0, 77, 1000000))
            feed(hub, 77, e.at_us, received);
        check_totals(hub, received);
    }

    printf("3. two receivers with interleaved edges\n");
    for (uint32_t offset : {0u, 100u, 250u, 700u, 30000u}) {
        printf("  offset %u us\n", static_cast<unsigned>(offset));
        const uint8_t ids[2] = {77, 142};
        FineOffsetComponent hubs[2];
        int received[2] = {0, 0};
        std::vector<Edge> edges = waveform(0, ids[0], 1000000);
        const std::vector<Edge> second = waveform(1, ids[1], 1000000 + offset);
        edges.insert(edges.end(), second.begin(), second.end());
        std::stable_sort(edges.begin(), edges.end(), [](const Edge& a, const Edge& b) { return a.at_us < b.at_us; });
        for (const Edge& e : edges)
            feed(hubs[e.hub], ids[e.hub], e.at_us, received[e.hub]);
        for (int h = 0; h < 2; h++) {
            printf("    hub %d: %d/%d\n", h, received[h], PACKETS);
            check_totals(hubs[h], received[h]);
        }
    }

    printf("%s (%d failures)\n", failures ? "FAILED" : "ALL PASSED", failures);
    return failures ? 1 : 0;
}
