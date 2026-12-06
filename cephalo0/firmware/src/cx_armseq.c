#include <string.h>
#include "cx/cx_armseq.h"
#include "cx/cx_math.h"
#include "cx/arm_tables_gen.h"

#define STEPS 6
#define SWING_SPEED 1500u
#define WINCH_SPEED 1000u
#define MM_PER_COUNT 0.0153f               /* [repo rev5/arms_actuators.json: 1 count = 0.0153 mm of cord] */
float aq_hinge_to_crank_deg(bool b, float th) {
  const float *T = b ? CX_ARM_B_TAB_THETA : CX_ARM_A_TAB_THETA, *P = b ? CX_ARM_B_TAB_PHI : CX_ARM_A_TAB_PHI;     /* theta decreasing from 0 */
  if (th >= T[0]) return P[0];
  for (int i = 1; i < 17; ++i) if (th >= T[i]) { const float f = (th - T[i - 1]) / (T[i] - T[i - 1]); return P[i - 1] + f * (P[i] - P[i - 1]); }
  return P[16];
}
static float target_theta(bool b, uint8_t t) { return t == AQ_PROP ? (b ? CX_ARM_B_PROP_SWING_DEG : CX_ARM_A_PROP_SWING_DEG) : t == AQ_LEGS ? (b ? CX_ARM_B_LEG_SWING_DEG : CX_ARM_A_LEG_SWING_DEG) : 0.0f; }
static uint16_t crank_counts(bool b, float phi) { const float phi0 = b ? CX_ARM_B_PHI0_DEG : CX_ARM_A_PHI0_DEG; return (uint16_t)cx_clampf(2048.0f + (phi0 - phi) * (4096.0f / 360.0f), 0.0f, 4095.0f); }
static uint16_t winch_counts(bool b, float th_deg) { const float lever = b ? CX_ARM_B_LEVER_MM : CX_ARM_A_LEVER_MM; return (uint16_t)cx_clampf(2048.0f - cx_absf(th_deg) * 0.01745329f * lever / MM_PER_COUNT, 0.0f, 4095.0f); }

uint8_t aq_build(armseq_t *q, bool b, uint8_t from, uint8_t to) {
  memset(q, 0, sizeof *q); q->rotor_b = b; q->target = to; q->from = from;
  if (from == to || from < AQ_STOWED || to > AQ_LEGS || to < AQ_STOWED) return 0;
  if (from != AQ_STOWED && to != AQ_STOWED) return 0;                           /* only stowed <-> deployed */
  const bool deploy = from == AQ_STOWED;
  const float th_end = target_theta(b, deploy ? to : from);
  const bool crank = !(b && (deploy ? to : from) == AQ_PROP);                    /* B has no crank in propeller mode: the swing is cord driven */
  uint8_t n = 0;
  for (uint8_t arm = 0; arm < 2; ++arm) {
    for (uint8_t k = 1; k <= STEPS; ++k) {
      const uint8_t kk = deploy ? k : (uint8_t)(STEPS - k);
      const float th = th_end * (float)kk / (float)STEPS;
      if (crank && n + 2u <= AQ_MAX) q->st[n++] = (aq_step){ arm, 2, crank_counts(b, aq_hinge_to_crank_deg(b, th)), SWING_SPEED };
      if (n + 1u <= AQ_MAX) q->st[n++] = (aq_step){ arm, 1, winch_counts(b, th), WINCH_SPEED };
    }
  }
  q->n = n; return n;
}
void aq_start(armseq_t *q) { q->idx = 0; q->state = q->n ? AQ_SEND : AQ_DONE; q->busy_retries = 0; }
void aq_abort(armseq_t *q) { if (q->state != AQ_DONE) q->state = AQ_IDLE; q->paused = true; }
bool aq_next(armseq_t *q, aq_step *out, uint32_t now) {            /* the step to send now, if the sequencer is in the SEND state and any retry delay is over */
  if (q->paused || q->state != AQ_SEND) return false;
  if (q->idx >= q->n) { q->state = AQ_DONE; return false; }
  if ((int32_t)(now - q->t_us) < 0) return false;
  *out = q->st[q->idx]; return true;
}
void aq_sent(armseq_t *q, uint32_t now) { q->state = AQ_WAIT_ACK; q->t_us = now; }
void aq_ack(armseq_t *q, uint8_t status, bool link_ok, uint32_t now) {
  if (q->state != AQ_WAIT_ACK) return;
  if (!link_ok) { q->state = AQ_FAIL; return; }
  if (status == RING_ST_OK) { q->state = AQ_WAIT_DONE; q->t_us = now; return; }
  if (status == RING_ST_BUSY && ++q->busy_retries < 200u) { q->n_busy++; q->state = AQ_SEND; q->t_us = now + 20000u; return; }   /* retry in 20 ms */
  q->state = AQ_FAIL;                                             /* SHED, BAD_ARG, anything else: stop and report */
}
void aq_status(armseq_t *q, const uint8_t *st, uint32_t now) {
  if (q->state != AQ_WAIT_DONE) return;
  const aq_step *s = &q->st[q->idx]; const uint8_t slot = (uint8_t)(s->bus * 3u + (uint8_t)(s->id - 1u));
  const uint16_t pos = cx_get_u16(st + 9u + 4u * (size_t)slot);
  const int32_t err = (int32_t)pos - (int32_t)s->pos;
  if (st[8] == 0xFFu && (uint32_t)(now - q->t_us) >= 60000u && err < 40 && err > -40) { q->n_steps_done++; q->idx++; q->busy_retries = 0; q->state = q->idx >= q->n ? AQ_DONE : AQ_SEND; q->t_us = now; }
  else if ((uint32_t)(now - q->t_us) > 6000000u) q->state = AQ_FAIL;       /* 6 s for one move [assumed]: the servo did not arrive */
}
