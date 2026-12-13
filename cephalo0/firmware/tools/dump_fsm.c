/* Prints the mode state machine tables as text for tools/fsm_figure.py and for the document.  Build: cc -std=c11 -Iinclude tools/dump_fsm.c src/cx_fsm.c -o dump_fsm */
#include <stdio.h>
#include "cx/cx_fsm.h"
int main(void) {
  printf("STATES");  for (int s = 0; s < S_COUNT; ++s) printf(" %s", fsm_state_name((fsm_state)s));  printf("\n");
  printf("EVENTS");  for (int e = 0; e < E_COUNT; ++e) printf(" %s", fsm_event_name((fsm_event)e));  printf("\n");
  printf("FAULTS");  for (int f = 0; f < F_COUNT; ++f) printf(" %s", fsm_fault_name((fsm_fault)f));  printf("\n");
  for (int s = 0; s < S_COUNT; ++s) { printf("T %s", fsm_state_name((fsm_state)s)); for (int e = 0; e < E_COUNT; ++e) { unsigned n = fsm_next((fsm_state)s, (fsm_event)e); if (n == X_IGN) printf(" ."); else if (n == X_REJ) printf(" x"); else printf(" %s", fsm_state_name((fsm_state)n)); } printf("\n"); }
  for (int f = 0; f < F_COUNT; ++f) { printf("F %s ", fsm_fault_name((fsm_fault)f)); for (int s = 0; s < S_COUNT; ++s) { const fsm_action a = fsm_fault_action((fsm_fault)f, (fsm_state)s); putchar(a == ACT_NONE ? 'N' : a == ACT_LAND ? 'L' : a == ACT_HOLD ? 'H' : 'K'); } printf("\n"); }
  return 0;
}
