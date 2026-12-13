#include "cx/cx_flight.h"
static flight_t g_flight;
void hal_target_init(void);
int main(void) { hal_target_init(); flight_init(&g_flight); for (;;) { flight_step(&g_flight, 0); } }
