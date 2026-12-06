// One-line summary of the last crash, for Home Assistant's "Last crash" sensor.
//
// Why: a sealed wand has no console anyone reads, so the core dump saved in
// flash is only useful if its gist reaches Home Assistant. The full dump stays
// in flash for `idf.py coredump-info` over USB; this line says what crashed,
// where, and which build, so you know whether that is worth doing.
//
// Pure C with no ESP-IDF dependency so it is unit-tested on the PC
// (test/test_crash_summary_host.c); crash_report.cpp feeds it from the dump.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Home Assistant drops sensor states longer than 255 characters.
#define CRASH_SUMMARY_MAX 240

typedef struct
{
    const char *reason;    // Panic reason saved in the dump; NULL or "" if none
    uint32_t exc_cause;    // Xtensa EXCCAUSE, named when there is no reason text
    const char *task;      // Task that crashed
    uint32_t pc;           // Where it crashed
    const uint32_t *bt;    // Backtrace (return addresses), may be NULL
    uint32_t bt_depth;
    bool bt_corrupted;     // The stack was damaged; the backtrace stops early
    const char *elf_sha;   // Hex SHA-256 of the crashing build's ELF
} crash_info_t;

// Writes e.g. "LoadProhibited in inference_task at 0x42012df5;
// backtrace 0x42012df5 0x420134eb; build 79fa4f34" into out (always
// terminated, at most CRASH_SUMMARY_MAX - 1 characters, safe inside a JSON
// string). Returns the length written.
size_t crash_summary_format(const crash_info_t *c, char *out, size_t out_len);

// Name of an Xtensa exception cause, or NULL if unknown.
const char *crash_exc_cause_name(uint32_t cause);

#ifdef __cplusplus
}
#endif
