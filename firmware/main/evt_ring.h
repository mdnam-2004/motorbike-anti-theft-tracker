/**
 * @file evt_ring.h
 * @brief Fixed-size event ring buffer (pure C, no ESP-IDF dependency).
 *
 * Holds security events (arm, disarm, alarm, tip-over) until they are delivered
 * over MQTT. When full, the oldest record is overwritten and counted as dropped.
 * The whole struct is stored as one NVS blob by evt_queue.c, so it must stay
 * plain data. Unit-tested on the host (firmware/test/host).
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define EVT_RING_CAP   32
#define EVT_RING_MAGIC 0x45565131u /* "EVQ1": bump when the layout changes */

typedef enum {
    EVT_TYPE_ARM = 1,
    EVT_TYPE_DISARM,
    EVT_TYPE_ALARM,
    EVT_TYPE_FALL,
} evt_type_t;

typedef enum {
    EVT_CAUSE_NONE = 0,
    EVT_CAUSE_MOTION,
    EVT_CAUSE_IGNITION,
    EVT_CAUSE_MOVED,
} evt_cause_t;

typedef struct {
    uint32_t id;     /* Monotonic, assigned by evt_ring_push (dedup on the dashboard) */
    uint32_t ts;     /* Unix UTC from GPS, 0 = unknown */
    int32_t  lat_e6; /* Latitude  x 1e6 */
    int32_t  lon_e6; /* Longitude x 1e6 */
    uint8_t  type;   /* evt_type_t */
    uint8_t  cause;  /* evt_cause_t */
    uint8_t  pos;    /* 0 = no position, 1 = live fix, 2 = last known fix */
    uint8_t  rsv;
} evt_rec_t;

typedef struct {
    uint32_t  magic;
    uint16_t  head;    /* Index of the oldest record */
    uint16_t  count;
    uint32_t  next_id;
    uint32_t  dropped; /* Records overwritten because the ring was full */
    evt_rec_t rec[EVT_RING_CAP];
} evt_ring_t;

void     evt_ring_init(evt_ring_t *r);
/** false if the blob is from another layout or corrupted */
bool     evt_ring_valid(const evt_ring_t *r);
/** Append (copies e, assigns e->id). Overwrites the oldest record when full. Returns the id. */
uint32_t evt_ring_push(evt_ring_t *r, const evt_rec_t *e);
/** Oldest record without removing it */
bool     evt_ring_peek(const evt_ring_t *r, evt_rec_t *out);
/** Remove the oldest record */
bool     evt_ring_pop(evt_ring_t *r);
uint16_t evt_ring_count(const evt_ring_t *r);

const char *evt_type_name(uint8_t type);
const char *evt_cause_name(uint8_t cause);

/**
 * @brief Event JSON for MQTT:
 *   {"id":7,"ts":1765000000,"type":"ALARM","cause":"MOTION","pos":1,"lat":21.0,"lon":105.8}
 * @return length written, or -1 if buf is too small
 */
int evt_to_json(const evt_rec_t *e, char *buf, size_t len);
