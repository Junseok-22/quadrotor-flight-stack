#include "cli.h"

#include <inttypes.h>
#include <stdbool.h>
#include <string.h>

#include "FreeRTOS.h"
#include "app.h"
#include "console.h"
#include "flight_loops.h"
#include "stm32f4.h"
#include "systime.h"
#include "task.h"

#ifndef FW_VERSION
#define FW_VERSION "unknown"
#endif

#define CLI_STACK 512u
#define LINE_MAX 64u
#define POLL_MS 10u

static StaticTask_t s_tcb;
static StackType_t s_stack[CLI_STACK];

static void cmd_help(const char *args);

static void cmd_version(const char *args) {
  (void)args;
  console_printf("quadrotor-fw %s, FreeRTOS %s\n", FW_VERSION, tskKERNEL_VERSION_NUMBER);
}

static void cmd_stats(const char *args) {
  (void)args;
  app_print_stats();
}

static void cmd_sensors(const char *args) {
  (void)args;
  app_print_sensors();
}

static void cmd_baro(const char *args) {
  if (strcmp(args, "zero") == 0) {
    flight_loops_baro_zero();
    console_puts("baro: altitude zero at the next reading\n");
  } else {
    console_puts("usage: baro zero\n");
  }
}

static void cmd_stress(const char *args) {
  if (strcmp(args, "on") == 0 || strcmp(args, "off") == 0) app_set_stress(args[1] == 'n');
  console_printf("stress: %s\n", app_stress() ? "on" : "off");
}

/* Queue many lines as fast as possible: exercises the TX ring and its drop accounting. */
static void cmd_flood(const char *args) {
  uint32_t n = 0;
  for (const char *p = args; *p >= '0' && *p <= '9' && n < 100000u; ++p) n = n * 10u + (uint32_t)(*p - '0');
  console_stats_t before, after;
  console_get_stats(&before);
  for (uint32_t i = 0; i < n; ++i) {
    console_printf("flood %05" PRIu32 " abcdefghijklmnopqrstuvwxyz0123456789\n", i);
  }
  console_get_stats(&after);
  console_printf("flood: %" PRIu32 " lines, %" PRIu32 " bytes dropped\n", n,
                 after.dropped_bytes - before.dropped_bytes);
}

static void cmd_reset(const char *args) {
  (void)args;
  console_puts("resetting\n");
  console_flush();
  SCB->AIRCR = SCB_AIRCR_VECTKEY | SCB_AIRCR_SYSRESETREQ;
  __asm volatile("dsb" ::: "memory");
  for (;;) {
  }
}

static const struct {
  const char *name, *help;
  void (*fn)(const char *args);
} kCommands[] = {
    {"help", "this list", cmd_help},
    {"version", "firmware and RTOS versions", cmd_version},
    {"stats", "console and sensor bus counters", cmd_stats},
    {"sensors", "latest IMU and barometer readings", cmd_sensors},
    {"baro", "zero: take the next reading as altitude zero", cmd_baro},
    {"stress", "on|off: 50 us critical section across every 10th tick", cmd_stress},
    {"flood", "N: print N lines as fast as possible", cmd_flood},
    {"reset", "software reset", cmd_reset},
};

static void cmd_help(const char *args) {
  (void)args;
  for (unsigned i = 0; i < sizeof kCommands / sizeof kCommands[0]; ++i) {
    console_printf("  %-8s %s\n", kCommands[i].name, kCommands[i].help);
  }
}

static void run(char *line) {
  char *args = line;
  while (*args && *args != ' ') ++args;
  if (*args) *args++ = '\0';
  while (*args == ' ') ++args;
  for (unsigned i = 0; i < sizeof kCommands / sizeof kCommands[0]; ++i) {
    if (strcmp(line, kCommands[i].name) == 0) {
      kCommands[i].fn(args);
      return;
    }
  }
  console_printf("unknown command '%s' (try help)\n", line);
}

static void cli_task(void *arg) {
  (void)arg;
  char line[LINE_MAX];
  size_t n = 0;
  bool overflow = false;
  for (;;) {
    char in[32];
    const size_t k = console_read(in, sizeof in);
    if (k == 0) {
      vTaskDelay(pdMS_TO_TICKS(POLL_MS));
      continue;
    }
    for (size_t i = 0; i < k; ++i) {
      const char c = in[i];
      if (c == '\r' || c == '\n') {
        if (n == 0 && !overflow) continue;
        console_puts("\n");
        line[n] = '\0';
        if (overflow) {
          console_printf("line too long (max %u characters)\n", (unsigned)(LINE_MAX - 1u));
        } else {
          run(line);
        }
        n = 0;
        overflow = false;
      } else if (c == '\b' || c == 0x7F) {
        if (n > 0) {
          --n;
          console_puts("\b \b");
        }
      } else if (c >= ' ' && c <= '~') {
        if (n < LINE_MAX - 1u) {
          line[n++] = c;
          console_printf("%c", c);
        } else {
          overflow = true;
        }
      }
    }
  }
}

void cli_start(void) { xTaskCreateStatic(cli_task, "cli", CLI_STACK, 0, 1, s_stack, &s_tcb); }
