/* Fault report: overrides the BSP's weak bsp_fault_handler. Prints the stacked registers
 * and the decoded fault status over the console, lights the red LED and halts.
 * (With motors attached this will also have to cut the outputs first.) */
#include <inttypes.h>

#include "bsp.h"
#include "console.h"

static const char *exception_name(uint32_t n) {
  switch (n) {
    case 2: return "NMI";
    case 3: return "HardFault";
    case 4: return "MemManage";
    case 5: return "BusFault";
    case 6: return "UsageFault";
    default: return n >= 16 ? "unhandled IRQ" : "exception";
  }
}

/* CFSR bits (ARMv7-M ARM B3.2.15): MMFSR [7:0], BFSR [15:8], UFSR [31:16]. */
static const struct {
  uint32_t bit;
  const char *name;
} kCfsr[] = {
    {1u << 0, "IACCVIOL"},   {1u << 1, "DACCVIOL"},     {1u << 3, "MUNSTKERR"},
    {1u << 4, "MSTKERR"},    {1u << 5, "MLSPERR"},      {1u << 8, "IBUSERR"},
    {1u << 9, "PRECISERR"},  {1u << 10, "IMPRECISERR"}, {1u << 11, "UNSTKERR"},
    {1u << 12, "STKERR"},    {1u << 13, "LSPERR"},      {1u << 16, "UNDEFINSTR"},
    {1u << 17, "INVSTATE"},  {1u << 18, "INVPC"},       {1u << 19, "NOCP"},
    {1u << 24, "UNALIGNED"}, {1u << 25, "DIVBYZERO"},
};

void bsp_fault_handler(const bsp_fault_info_t *f) {
  console_panic(); /* polled from here on; queued output goes out first */
  console_printf("\n*** FAULT: %s (exception %" PRIu32 ") ***\n", exception_name(f->exception),
                 f->exception);
  if (f->exception >= 16) {
    console_printf("IRQ %" PRIu32 " fired with no handler installed\n", f->exception - 16u);
  } else {
    console_printf("pc 0x%08" PRIx32 "  lr 0x%08" PRIx32 "  xpsr 0x%08" PRIx32 "\n", f->pc, f->lr,
                   f->xpsr);
    console_printf("r0 0x%08" PRIx32 "  r1 0x%08" PRIx32 "  r2 0x%08" PRIx32 "  r3 0x%08" PRIx32
                   "  r12 0x%08" PRIx32 "\n",
                   f->r0, f->r1, f->r2, f->r3, f->r12);
    console_printf("cfsr 0x%08" PRIx32 "  hfsr 0x%08" PRIx32 " ", f->cfsr, f->hfsr);
    if (f->hfsr & (1u << 30)) console_puts(" FORCED");
    for (unsigned i = 0; i < sizeof kCfsr / sizeof kCfsr[0]; ++i) {
      if (f->cfsr & kCfsr[i].bit) console_printf(" %s", kCfsr[i].name);
    }
    console_puts("\n");
    if (f->cfsr & (1u << 7)) console_printf("mmfar 0x%08" PRIx32 "\n", f->mmfar);
    if (f->cfsr & (1u << 15)) console_printf("bfar 0x%08" PRIx32 "\n", f->bfar);
  }
  console_flush();
  bsp_led(LED_RED, true);
  for (;;) {
  }
}
