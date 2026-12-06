/* Arm deploy and stow sequencer.  Waypoints come from the rev5 linkage tables (arm_tables_gen.h): for each hinge angle step a crank move of the exit-hinge servo (STS3250) and a
   cord payout move of the winch servo (STS3215).  Big servos move one at a time (the serialisation rule), so the steps are strictly sequential per rotor board.
   The third servo of each arm (SCS0009) is not driven: the repo gives no role for it (finding). */
#pragma once
#include "cx_types.h"
#include "cx_ring.h"
#define AQ_MAX 48
enum { AQ_STOWED = 1, AQ_PROP = 2, AQ_LEGS = 3 };
typedef struct { uint8_t bus, id; uint16_t pos, speed; } aq_step;
typedef struct {
  aq_step st[AQ_MAX]; uint8_t n, idx, target, from; bool rotor_b;
  enum { AQ_IDLE = 0, AQ_SEND, AQ_WAIT_ACK, AQ_WAIT_DONE, AQ_DONE, AQ_FAIL } state; uint32_t t_us; uint8_t busy_retries; uint32_t n_busy, n_steps_done; bool paused;
} armseq_t;
uint8_t aq_build(armseq_t *q, bool rotor_b, uint8_t from, uint8_t to);          /* returns the number of steps (0 = nothing to do or not supported) */
float aq_hinge_to_crank_deg(bool rotor_b, float theta_deg);                     /* table interpolation */
void aq_start(armseq_t *q);
void aq_abort(armseq_t *q);                                                     /* stop where it is (HOLD) */
/* Event driven use: the flight code asks aq_next for a step to send, tells aq_sent, passes the ring reply to aq_ack, and passes every STATUS block (33 bytes) to aq_status. */
bool aq_next(armseq_t *q, aq_step *out, uint32_t now_us);
void aq_sent(armseq_t *q, uint32_t now_us);
void aq_ack(armseq_t *q, uint8_t status, bool link_ok, uint32_t now_us);
void aq_status(armseq_t *q, const uint8_t *status33, uint32_t now_us);
