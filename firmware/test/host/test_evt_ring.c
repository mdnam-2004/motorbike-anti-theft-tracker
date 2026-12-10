/* Host test: store-and-forward event ring (order, overflow, JSON, blob validation) */
#include "unit.h"
#include "evt_ring.h"

static evt_rec_t mk(uint8_t type, uint32_t ts)
{
    evt_rec_t e = { .type = type, .ts = ts };
    return e;
}

static void test_fifo_order(void)
{
    evt_ring_t r;
    evt_ring_init(&r);
    evt_rec_t e, out;
    CHECK(!evt_ring_peek(&r, &out));
    CHECK(!evt_ring_pop(&r));
    for (uint32_t i = 0; i < 5; i++) { e = mk(EVT_TYPE_ALARM, 100 + i); CHECK(evt_ring_push(&r, &e) == i + 1); }
    CHECK(evt_ring_count(&r) == 5);
    for (uint32_t i = 0; i < 5; i++) {
        CHECK(evt_ring_peek(&r, &out));
        CHECK(out.id == i + 1 && out.ts == 100 + i);
        CHECK(evt_ring_pop(&r));
    }
    CHECK(evt_ring_count(&r) == 0);
}

static void test_overflow_keeps_newest(void)
{
    evt_ring_t r;
    evt_ring_init(&r);
    evt_rec_t e, out;
    const int extra = 7;
    for (int i = 0; i < EVT_RING_CAP + extra; i++) { e = mk(EVT_TYPE_ARM, (uint32_t)i); evt_ring_push(&r, &e); }
    CHECK(evt_ring_count(&r) == EVT_RING_CAP);
    CHECK(r.dropped == (uint32_t)extra);
    CHECK(evt_ring_peek(&r, &out));
    CHECK(out.ts == (uint32_t)extra);              /* Oldest surviving record */
    CHECK(out.id == (uint32_t)extra + 1);
    for (int i = 0; i < EVT_RING_CAP - 1; i++) evt_ring_pop(&r);
    CHECK(evt_ring_peek(&r, &out));
    CHECK(out.ts == (uint32_t)(EVT_RING_CAP + extra - 1));   /* Newest */
}

static void test_wraparound_interleaved(void)
{
    evt_ring_t r;
    evt_ring_init(&r);
    evt_rec_t e, out;
    uint32_t expect_ts = 0, next_ts = 0;
    for (int round = 0; round < 200; round++) {   /* Push 3, pop 2: head wraps many times */
        for (int k = 0; k < 3 && evt_ring_count(&r) < EVT_RING_CAP; k++) { e = mk(EVT_TYPE_FALL, next_ts++); evt_ring_push(&r, &e); }
        for (int k = 0; k < 2; k++) {
            if (!evt_ring_peek(&r, &out)) break;
            CHECK(out.ts == expect_ts);
            expect_ts++;
            evt_ring_pop(&r);
        }
    }
    CHECK(r.dropped == 0);
    CHECK(evt_ring_valid(&r));
}

static void test_json(void)
{
    char buf[160];
    evt_rec_t e = { .id = 7, .ts = 1765000000, .type = EVT_TYPE_ALARM, .cause = EVT_CAUSE_MOTION,
                    .pos = 1, .lat_e6 = 21004567, .lon_e6 = 105843210 };
    CHECK(evt_to_json(&e, buf, sizeof(buf)) > 0);
    CHECK_STR(buf, "{\"id\":7,\"ts\":1765000000,\"type\":\"ALARM\",\"cause\":\"MOTION\",\"pos\":1,"
                   "\"lat\":21.004567,\"lon\":105.843210}");

    evt_rec_t s = { .id = 1, .type = EVT_TYPE_ARM, .pos = 2, .lat_e6 = -123, .lon_e6 = -33856000 };
    CHECK(evt_to_json(&s, buf, sizeof(buf)) > 0);
    CHECK_STR(buf, "{\"id\":1,\"ts\":0,\"type\":\"ARM\",\"cause\":\"\",\"pos\":2,\"lat\":-0.000123,\"lon\":-33.856000}");

    evt_rec_t n = { .id = 2, .type = EVT_TYPE_DISARM };
    CHECK(evt_to_json(&n, buf, sizeof(buf)) > 0);
    CHECK_STR(buf, "{\"id\":2,\"ts\":0,\"type\":\"DISARM\",\"cause\":\"\",\"pos\":0}");

    char tiny[20];
    CHECK(evt_to_json(&e, tiny, sizeof(tiny)) == -1);   /* Too small: reported, no overflow */
}

static void test_blob_validation(void)
{
    evt_ring_t r;
    evt_ring_init(&r);
    CHECK(evt_ring_valid(&r));
    r.magic = 0xDEADBEEF;             CHECK(!evt_ring_valid(&r));
    evt_ring_init(&r); r.count = EVT_RING_CAP + 1; CHECK(!evt_ring_valid(&r));
    evt_ring_init(&r); r.head = EVT_RING_CAP;      CHECK(!evt_ring_valid(&r));
}

int main(void)
{
    RUN(test_fifo_order);
    RUN(test_overflow_keeps_newest);
    RUN(test_wraparound_interleaved);
    RUN(test_json);
    RUN(test_blob_validation);
    return REPORT();
}
