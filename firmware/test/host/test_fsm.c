/* Host test: every (state, event) pair of the ARM/DISARM/ALARM state machine */
#include "unit.h"
#include "fsm.h"

static const fsm_event_t ALL[] = { FSM_EVT_ARM, FSM_EVT_DISARM, FSM_EVT_MOTION, FSM_EVT_IGNITION_ON,
                                   FSM_EVT_TIMEOUT, FSM_EVT_GEOFENCE };
#define N_EVT (sizeof(ALL) / sizeof(ALL[0]))

/* Expected next state, rows = state, columns = ALL[] */
static const fsm_state_t EXPECT[3][N_EVT] = {
    /*            ARM            DISARM             MOTION          IGN_ON          TIMEOUT         GEOFENCE */
    [FSM_STATE_DISARMED] = { FSM_STATE_ARMED, FSM_STATE_DISARMED, FSM_STATE_DISARMED, FSM_STATE_DISARMED, FSM_STATE_DISARMED, FSM_STATE_DISARMED },
    [FSM_STATE_ARMED]    = { FSM_STATE_ARMED, FSM_STATE_DISARMED, FSM_STATE_ALARM,    FSM_STATE_ALARM,    FSM_STATE_ARMED,    FSM_STATE_ALARM },
    [FSM_STATE_ALARM]    = { FSM_STATE_ALARM, FSM_STATE_DISARMED, FSM_STATE_ALARM,    FSM_STATE_ALARM,    FSM_STATE_ARMED,    FSM_STATE_ALARM },
};

static void test_transition_table(void)
{
    for (int s = 0; s < 3; s++)
        for (size_t e = 0; e < N_EVT; e++) {
            fsm_init();
            fsm_restore((fsm_state_t)s);
            fsm_state_t got = fsm_handle_event(ALL[e]);
            if (got != EXPECT[s][e])
                printf("  state %s + event %d -> %s, expected %s\n", fsm_state_name(s), (int)ALL[e],
                       fsm_state_name(got), fsm_state_name(EXPECT[s][e]));
            CHECK(got == EXPECT[s][e]);
            CHECK(fsm_get_state() == got);
        }
}

static void test_demo_scenario(void)
{
    /* Card ARM -> shake -> ALARM -> siren timeout -> ARMED -> card DISARM */
    fsm_init();
    CHECK(fsm_get_state() == FSM_STATE_DISARMED);
    CHECK(fsm_handle_event(FSM_EVT_ARM) == FSM_STATE_ARMED);
    CHECK(fsm_handle_event(FSM_EVT_MOTION) == FSM_STATE_ALARM);
    CHECK(fsm_handle_event(FSM_EVT_TIMEOUT) == FSM_STATE_ARMED);
    CHECK(fsm_handle_event(FSM_EVT_DISARM) == FSM_STATE_DISARMED);
    CHECK_STR(fsm_state_name(FSM_STATE_ALARM), "ALARM");
}

int main(void)
{
    RUN(test_transition_table);
    RUN(test_demo_scenario);
    return REPORT();
}
