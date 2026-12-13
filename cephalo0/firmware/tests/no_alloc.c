/* Linked into every host test when CX_NOMALLOC=ON: any heap call from the firmware (or the test) aborts with a message.  The C runtime's own start-up must not allocate either. */
#include <stdlib.h>
#include <unistd.h>
#include <string.h>
static void die(const char *w) { const char *m = "NO-ALLOC VIOLATION: "; (void)!write(2, m, strlen(m)); (void)!write(2, w, strlen(w)); (void)!write(2, "\n", 1); _exit(97); }
void *malloc(size_t n) { (void)n; die("malloc"); return 0; }
void *calloc(size_t a, size_t b) { (void)a; (void)b; die("calloc"); return 0; }
void *realloc(void *p, size_t n) { (void)p; (void)n; die("realloc"); return 0; }
void free(void *p) { if (p) die("free of a non-null pointer"); }
