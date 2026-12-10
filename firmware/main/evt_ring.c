/**
 * @file evt_ring.c
 * @brief Fixed-size event ring buffer (see evt_ring.h).
 */

#include "evt_ring.h"

#include <stdio.h>
#include <string.h>

void evt_ring_init(evt_ring_t *r)
{
    memset(r, 0, sizeof(*r));
    r->magic = EVT_RING_MAGIC;
    r->next_id = 1;
}

bool evt_ring_valid(const evt_ring_t *r)
{
    return r->magic == EVT_RING_MAGIC && r->head < EVT_RING_CAP &&
           r->count <= EVT_RING_CAP && r->next_id != 0;
}

uint32_t evt_ring_push(evt_ring_t *r, const evt_rec_t *e)
{
    uint16_t idx;
    if (r->count == EVT_RING_CAP) {
        /* Full: overwrite the oldest record */
        idx = r->head;
        r->head = (uint16_t)((r->head + 1) % EVT_RING_CAP);
        r->dropped++;
    } else {
        idx = (uint16_t)((r->head + r->count) % EVT_RING_CAP);
        r->count++;
    }
    r->rec[idx] = *e;
    r->rec[idx].id = r->next_id++;
    if (r->next_id == 0) r->next_id = 1;   /* 0 is reserved as "invalid" */
    return r->rec[idx].id;
}

bool evt_ring_peek(const evt_ring_t *r, evt_rec_t *out)
{
    if (r->count == 0) return false;
    *out = r->rec[r->head];
    return true;
}

bool evt_ring_pop(evt_ring_t *r)
{
    if (r->count == 0) return false;
    r->head = (uint16_t)((r->head + 1) % EVT_RING_CAP);
    r->count--;
    return true;
}

uint16_t evt_ring_count(const evt_ring_t *r) { return r->count; }

const char *evt_type_name(uint8_t type)
{
    switch (type) {
    case EVT_TYPE_ARM:    return "ARM";
    case EVT_TYPE_DISARM: return "DISARM";
    case EVT_TYPE_ALARM:  return "ALARM";
    case EVT_TYPE_FALL:   return "FALL";
    default:              return "UNKNOWN";
    }
}

const char *evt_cause_name(uint8_t cause)
{
    switch (cause) {
    case EVT_CAUSE_MOTION:   return "MOTION";
    case EVT_CAUSE_IGNITION: return "IGNITION";
    case EVT_CAUSE_MOVED:    return "MOVED";
    default:                 return "";
    }
}

/* Print a x1e6 fixed-point coordinate without floating point ("-0.000123" safe) */
static int fmt_e6(char *buf, size_t len, int32_t v)
{
    long long a = v < 0 ? -(long long)v : (long long)v;
    return snprintf(buf, len, "%s%lld.%06lld", v < 0 ? "-" : "", a / 1000000, a % 1000000);
}

int evt_to_json(const evt_rec_t *e, char *buf, size_t len)
{
    int n = snprintf(buf, len, "{\"id\":%lu,\"ts\":%lu,\"type\":\"%s\",\"cause\":\"%s\",\"pos\":%u",
                     (unsigned long)e->id, (unsigned long)e->ts, evt_type_name(e->type),
                     evt_cause_name(e->cause), (unsigned)e->pos);
    if (n < 0 || (size_t)n >= len) return -1;
    if (e->pos) {
        char la[16], lo[16];
        fmt_e6(la, sizeof(la), e->lat_e6);
        fmt_e6(lo, sizeof(lo), e->lon_e6);
        n += snprintf(buf + n, len - n, ",\"lat\":%s,\"lon\":%s", la, lo);
        if ((size_t)n >= len) return -1;
    }
    n += snprintf(buf + n, len - n, "}");
    return (size_t)n >= len ? -1 : n;
}
