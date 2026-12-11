// Setting validation rules. See settings_rules.h.
#include "settings_rules.h"

#include <string.h>

static bool is_lower_alnum(char c)
{
    return (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9');
}

static bool is_alnum(char c)
{
    return is_lower_alnum(c) || (c >= 'A' && c <= 'Z');
}

bool sr_valid_device_id(const char *s)
{
    if (!s)
        return false;
    size_t n = strlen(s);
    if (n < 1 || n > 32)
        return false;
    for (size_t i = 0; i < n; i++)
    {
        if (!is_lower_alnum(s[i]) && s[i] != '_' && s[i] != '-')
            return false;
    }
    return true;
}

bool sr_valid_text(const char *s, size_t max_len, bool allow_empty)
{
    if (!s)
        return false;
    size_t n = strlen(s);
    if (n == 0)
        return allow_empty;
    if (n > max_len)
        return false;
    for (size_t i = 0; i < n; i++)
    {
        unsigned char c = (unsigned char)s[i];
        if (c < 0x20 || c > 0x7E || c == '"' || c == '\\')
            return false;
    }
    return true;
}

bool sr_valid_wpa2_pass(const char *s)
{
    if (!s)
        return false;
    size_t n = strlen(s);
    if (n < 8 || n > 63)
        return false;
    for (size_t i = 0; i < n; i++)
    {
        unsigned char c = (unsigned char)s[i];
        if (c < 0x20 || c > 0x7E)
            return false;
    }
    return true;
}

bool sr_valid_wifi_pass(const char *s)
{
    return s && (s[0] == '\0' || sr_valid_wpa2_pass(s));
}

bool sr_parse_ipv4(const char *s, uint32_t *out)
{
    if (!s)
        return false;
    uint32_t addr = 0;
    for (int part = 0; part < 4; part++)
    {
        if (*s < '0' || *s > '9')
            return false;
        uint32_t v = 0;
        int digits = 0;
        while (*s >= '0' && *s <= '9')
        {
            v = v * 10 + (uint32_t)(*s - '0');
            if (++digits > 3 || v > 255)
                return false;
            s++;
        }
        addr = (addr << 8) | v;
        if (part < 3)
        {
            if (*s != '.')
                return false;
            s++;
        }
    }
    if (*s != '\0')
        return false;
    if (out)
        *out = addr;
    return true;
}

bool sr_valid_ipv4(const char *s)
{
    return sr_parse_ipv4(s, NULL);
}

bool sr_valid_netmask(const char *s)
{
    uint32_t m;
    if (!sr_parse_ipv4(s, &m) || m == 0)
        return false;
    uint32_t inv = ~m;
    return (inv & (inv + 1)) == 0; // ~mask must be 0...01...1
}

bool sr_valid_host(const char *s)
{
    if (!s)
        return false;
    size_t n = strlen(s);
    if (n < 1 || n > 63 || s[0] == '.' || s[0] == '-')
        return false;
    for (size_t i = 0; i < n; i++)
    {
        if (!is_alnum(s[i]) && s[i] != '.' && s[i] != '-')
            return false;
    }
    return true;
}

bool sr_valid_hostname(const char *s)
{
    if (!s)
        return false;
    size_t n = strlen(s);
    if (n < 1 || n > 32 || s[0] == '-' || s[n - 1] == '-')
        return false;
    for (size_t i = 0; i < n; i++)
    {
        if (!is_alnum(s[i]) && s[i] != '-')
            return false;
    }
    return true;
}

bool sr_parse_int(const char *s, int32_t min, int32_t max, int32_t *out)
{
    if (!s || !*s)
        return false;
    bool neg = false;
    if (*s == '-')
    {
        neg = true;
        s++;
        if (!*s)
            return false;
    }
    int64_t v = 0;
    for (; *s; s++)
    {
        if (*s < '0' || *s > '9')
            return false;
        v = v * 10 + (*s - '0');
        if (v > 2147483648LL)
            return false;
    }
    if (neg)
        v = -v;
    if (v < min || v > max)
        return false;
    if (out)
        *out = (int32_t)v;
    return true;
}

// scheme://host[:port][path] with one of the given schemes, at most 127 characters.
static bool valid_uri(const char *s, const char *const *schemes, size_t n_schemes)
{
    if (!s || strlen(s) > 127)
        return false;
    const char *p = NULL;
    for (size_t i = 0; i < n_schemes; i++)
    {
        size_t n = strlen(schemes[i]);
        if (strncmp(s, schemes[i], n) == 0)
        {
            p = s + n;
            break;
        }
    }
    if (!p)
        return false;

    // Host up to ':' or '/' or end
    char host[64];
    size_t h = 0;
    while (*p && *p != ':' && *p != '/')
    {
        if (h + 1 >= sizeof(host))
            return false;
        host[h++] = *p++;
    }
    host[h] = '\0';
    if (!sr_valid_host(host))
        return false;

    if (*p == ':')
    {
        p++;
        char port[8];
        size_t k = 0;
        while (*p && *p != '/')
        {
            if (k + 1 >= sizeof(port))
                return false;
            port[k++] = *p++;
        }
        port[k] = '\0';
        if (!sr_parse_int(port, 1, 65535, NULL) || port[0] == '-')
            return false;
    }

    // Optional path: printable, no spaces or quotes
    for (; *p; p++)
    {
        unsigned char c = (unsigned char)*p;
        if (c <= 0x20 || c > 0x7E || c == '"' || c == '\\')
            return false;
    }
    return true;
}

bool sr_valid_mqtt_uri(const char *s)
{
    static const char *const schemes[] = {"mqtt://", "mqtts://", "ws://", "wss://"};
    return valid_uri(s, schemes, sizeof(schemes) / sizeof(schemes[0]));
}

bool sr_valid_collector_url(const char *s)
{
    static const char *const schemes[] = {"wss://", "ws://"};
    return s && (s[0] == '\0' || valid_uri(s, schemes, sizeof(schemes) / sizeof(schemes[0])));
}

bool sr_valid_collector_token(const char *s)
{
    if (!s)
        return false;
    const size_t n = strlen(s);
    if (n == 0)
        return true;
    if (n < 24 || n > 80)
        return false;
    for (; *s; s++)
    {
        const char c = *s;
        if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || strchr("-_.~+/=", c)))
            return false;
    }
    return true;
}

static int b64_value(char c)
{
    if (c >= 'A' && c <= 'Z') return c - 'A';
    if (c >= 'a' && c <= 'z') return c - 'a' + 26;
    if (c >= '0' && c <= '9') return c - '0' + 52;
    if (c == '+') return 62;
    if (c == '/') return 63;
    return -1;
}

// Standard base64 with '=' padding. False on bad input or if it doesn't fit.
static bool b64_decode(const char *in, char *out, size_t out_len)
{
    size_t n = strlen(in), o = 0;
    if (n == 0 || n % 4 != 0)
        return false;
    for (size_t i = 0; i < n; i += 4)
    {
        int v[4];
        for (int k = 0; k < 4; k++)
        {
            char c = in[i + k];
            v[k] = (c == '=' && i + 4 == n && k >= 2) ? 0 : b64_value(c);
            if (v[k] < 0)
                return false;
        }
        if (in[i + 2] == '=' && in[i + 3] != '=')
            return false;
        unsigned triple = ((unsigned)v[0] << 18) | ((unsigned)v[1] << 12) | ((unsigned)v[2] << 6) | (unsigned)v[3];
        int bytes = (in[i + 2] == '=') ? 1 : (in[i + 3] == '=') ? 2 : 3;
        for (int k = 0; k < bytes; k++)
        {
            if (o + 1 >= out_len)
                return false;
            out[o++] = (char)((triple >> (16 - 8 * k)) & 0xFF);
        }
    }
    out[o] = '\0';
    return true;
}

bool sr_basic_auth_matches(const char *header, const char *password)
{
    if (!header || !password || strncmp(header, "Basic ", 6) != 0)
        return false;
    char dec[160];
    if (!b64_decode(header + 6, dec, sizeof(dec)))
        return false;
    const char *colon = strchr(dec, ':');
    if (!colon)
        return false;
    const char *got = colon + 1;
    size_t got_len = strlen(got), want_len = strlen(password);
    unsigned diff = (unsigned)(got_len ^ want_len);
    for (size_t i = 0; i < want_len; i++)
        diff |= (unsigned char)password[i] ^ (unsigned char)(i < got_len ? got[i] : 0);
    return diff == 0;
}

bool sr_valid_static_ip_set(const char *ip, const char *gw, const char *nm, const char *dns)
{
    bool any = (ip && ip[0]) || (gw && gw[0]) || (nm && nm[0]);
    if (!any)
        return !dns || !dns[0]; // DNS alone makes no sense with DHCP

    uint32_t a, g, m;
    if (!sr_parse_ipv4(ip, &a) || !sr_parse_ipv4(gw, &g) || !sr_valid_netmask(nm))
        return false;
    sr_parse_ipv4(nm, &m);
    if ((a & m) != (g & m) || a == g)
        return false;
    if ((a & ~m) == 0 || (a & ~m) == ~m) // Network or broadcast address
        return false;
    if (dns && dns[0] && !sr_valid_ipv4(dns))
        return false;
    return true;
}
