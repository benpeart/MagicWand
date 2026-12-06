// The last crash saved in the coredump partition, summarised for Home
// Assistant. See crash_summary.h for the format.
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

// "none", a one-line crash summary, or why there is none. Reads the dump on
// the first call only (a few ms of flash reads), so the cost is paid by the
// first diagnostics publish, not by every wake's boot.
const char *crash_report_summary(void);

#ifdef __cplusplus
}
#endif
