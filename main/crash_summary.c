// One-line crash summary. See crash_summary.h.
#include "crash_summary.h"

#include <stdio.h>
#include <string.h>

const char *crash_exc_cause_name(uint32_t cause)
{
    switch (cause)
    {
    case 0: return "IllegalInstruction";
    case 1: return "Syscall";
    case 2: return "InstructionFetchError";
    case 3: return "LoadStoreError";
    case 4: return "Level1Interrupt";
    case 5: return "Alloca";
    case 6: return "IntegerDivideByZero";
    case 8: return "Privileged";
    case 9: return "LoadStoreAlignment";
    case 12: return "InstrPIFDataError";
    case 13: return "LoadStorePIFDataError";
    case 14: return "InstrPIFAddrError";
    case 15: return "LoadStorePIFAddrError";
    case 16: return "InstTLBMiss";
    case 17: return "InstTLBMultiHit";
    case 18: return "InstFetchPrivilege";
    case 20: return "InstFetchProhibited";
    case 24: return "LoadStoreTLBMiss";
    case 25: return "LoadStoreTLBMultiHit";
    case 26: return "LoadStorePrivilege";
    case 28: return "LoadProhibited";
    case 29: return "StoreProhibited";
    default: return NULL;
    }
}

// Appends text, keeping only characters that are safe in a JSON string and on
// one line: quotes and backslashes become ', control characters a space, runs
// of spaces collapse, and at most max_chars are taken.
static void append_clean(char *out, size_t cap, size_t *len, const char *s, size_t max_chars)
{
    if (!s)
        return;
    size_t taken = 0;
    for (; *s && taken < max_chars && *len + 1 < cap; s++)
    {
        unsigned char ch = (unsigned char)*s;
        if (ch == '"' || ch == '\\')
            ch = '\'';
        else if (ch < 0x20 || ch >= 0x7F)
            ch = ' ';
        if (ch == ' ' && (*len == 0 || out[*len - 1] == ' '))
            continue;
        out[(*len)++] = (char)ch;
        taken++;
    }
    out[*len] = '\0';
}

static void trim_trailing(char *out, size_t *len)
{
    while (*len && (out[*len - 1] == ' ' || out[*len - 1] == '.' || out[*len - 1] == ','))
        out[--(*len)] = '\0';
}

// Appends formatted text only if all of it fits.
static bool append_whole(char *out, size_t cap, size_t *len, const char *text)
{
    size_t n = strlen(text);
    if (*len + n + 1 > cap)
        return false;
    memcpy(out + *len, text, n + 1);
    *len += n;
    return true;
}

size_t crash_summary_format(const crash_info_t *c, char *out, size_t out_len)
{
    if (!out || out_len == 0)
        return 0;
    size_t cap = out_len < CRASH_SUMMARY_MAX ? out_len : CRASH_SUMMARY_MAX;
    size_t len = 0;
    out[0] = '\0';
    if (!c)
        return 0;

    // What happened: the saved reason, else the exception's name.
    if (c->reason && c->reason[0])
        append_clean(out, cap, &len, c->reason, 80);
    trim_trailing(out, &len);
    if (len == 0)
    {
        const char *name = crash_exc_cause_name(c->exc_cause);
        char buf[24];
        if (!name)
        {
            snprintf(buf, sizeof(buf), "EXCCAUSE %u", (unsigned)c->exc_cause);
            name = buf;
        }
        append_clean(out, cap, &len, name, 24);
    }

    // Where: task and PC, then as much backtrace as fits, build ID last but
    // always kept (it says which ELF decodes the addresses).
    char build[32] = "";
    if (c->elf_sha && c->elf_sha[0])
    {
        char sha[9];
        size_t n = 0;
        append_clean(sha, sizeof(sha), &n, c->elf_sha, 8);
        snprintf(build, sizeof(build), "; build %s", sha);
    }
    size_t reserve = strlen(build);
    if (reserve + 1 >= cap)
    {
        build[0] = '\0'; // Buffer too small for it; keep what happened instead
        reserve = 0;
    }

    append_whole(out, cap - reserve, &len, " in ");
    append_clean(out, cap - reserve, &len, (c->task && c->task[0]) ? c->task : "?", 16);
    char pc[24];
    snprintf(pc, sizeof(pc), " at 0x%08x", (unsigned)c->pc);
    append_whole(out, cap - reserve, &len, pc);

    if (c->bt && c->bt_depth)
    {
        if (append_whole(out, cap - reserve, &len, "; backtrace"))
        {
            uint32_t shown = 0;
            for (; shown < c->bt_depth; shown++)
            {
                char a[16];
                snprintf(a, sizeof(a), " 0x%08x", (unsigned)c->bt[shown]);
                // Leave room for the " ..." marker.
                if (len + strlen(a) + 4 + 1 > cap - reserve)
                    break;
                append_whole(out, cap - reserve, &len, a);
            }
            if (shown < c->bt_depth || c->bt_corrupted)
                append_whole(out, cap - reserve, &len, " ...");
        }
    }
    else if (c->bt_corrupted)
    {
        append_whole(out, cap - reserve, &len, "; stack corrupted");
    }

    append_whole(out, cap, &len, build);
    return len;
}
