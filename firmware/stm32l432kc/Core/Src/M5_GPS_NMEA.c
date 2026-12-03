#include "M5_GPS_NMEA.h"
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#define M5_GPS_MAX_SENTENCE_LEN 100u

static int hexval(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

/* Copia el campo NMEA sin confundir indices cuando hay campos vacios. */
static bool field(const char *s, unsigned target, char *out, size_t cap)
{
    unsigned current = 0;
    size_t n = 0;
    if (!s || !out || cap < 2) return false;
    out[0] = '\0';
    for (const char *p = s; *p && *p != '*'; ++p) {
        if (*p == ',') {
            ++current;
            continue;
        }
        if (current == target) {
            if (n + 1 >= cap) return false;
            out[n++] = *p;
        }
    }
    out[n] = '\0';
    return current >= target;
}

/* Convierte ddmm.mmmm o dddmm.mmmm a grados decimales sin atof/strtod. */
static bool coordinate(const char *raw, char hemisphere, bool is_lat, double *deg)
{
    unsigned whole = 0;
    double fraction = 0.0;
    double factor = 0.1;
    unsigned chars = 0;
    bool decimal_seen = false;
    if (!raw || !deg || !*raw) return false;
    for (const char *p=raw; *p; ++p) {
        if (*p == '.') {
            if (decimal_seen) return false;
            decimal_seen = true;
        } else if (*p >= '0' && *p <= '9') {
            if (!decimal_seen) {
                if (whole > 999999u) return false;
                whole = whole * 10u + (unsigned)(*p - '0');
                ++chars;
            } else {
                fraction += (double)(*p - '0') * factor;
                factor *= 0.1;
            }
        } else return false;
    }
    if (chars < (is_lat ? 4u : 5u)) return false;
    unsigned degrees = whole / 100u;
    double minutes = (double)(whole % 100u) + fraction;
    if (minutes >= 60.0 || degrees > (is_lat ? 90u : 180u)) return false;
    if (degrees == (is_lat ? 90u : 180u) && minutes > 0.0) return false;
    if (is_lat && hemisphere != 'N' && hemisphere != 'S') return false;
    if (!is_lat && hemisphere != 'E' && hemisphere != 'W') return false;
    *deg = (double)degrees + minutes / 60.0;
    if (hemisphere == 'S' || hemisphere == 'W') *deg = -*deg;
    return true;
}

M5_GPS_Status_t M5_GPS_ParsePosition(const char *s, M5_GPS_Fix_t *out)
{
    if (!s || !out || !*s) return M5_GPS_NO_DATA;
    size_t len = 0;
    while (len < M5_GPS_MAX_SENTENCE_LEN && s[len]) ++len;
    if (len == M5_GPS_MAX_SENTENCE_LEN || len < 10 || s[0] != '$') return M5_GPS_BAD_FORMAT;
    const char *star = strchr(s, '*');
    if (!star || star + 3 != s + len) return M5_GPS_BAD_FORMAT;
    int h0 = hexval(star[1]), h1 = hexval(star[2]);
    if (h0 < 0 || h1 < 0) return M5_GPS_BAD_FORMAT;
    uint8_t x = 0;
    for (const char *p = s + 1; p < star; ++p) x ^= (uint8_t)*p;
    if (x != (uint8_t)(h0 * 16 + h1)) return M5_GPS_BAD_CHECKSUM;
    if (s[1] == '\0' || s[2] == '\0' || s[3] == '\0' || s[4] == '\0' || s[5] == '\0') return M5_GPS_BAD_FORMAT;
    unsigned lat_idx, lh_idx, lon_idx, loh_idx, valid_idx;
    bool gga = (s[3]=='G' && s[4]=='G' && s[5]=='A');
    bool gll = (s[3]=='G' && s[4]=='L' && s[5]=='L');
    bool rmc = (s[3]=='R' && s[4]=='M' && s[5]=='C');
    if (gga) { lat_idx=2; lh_idx=3; lon_idx=4; loh_idx=5; valid_idx=6; }
    else if (gll) { lat_idx=1; lh_idx=2; lon_idx=3; loh_idx=4; valid_idx=6; }
    else if (rmc) { lat_idx=3; lh_idx=4; lon_idx=5; loh_idx=6; valid_idx=2; }
    else return M5_GPS_UNSUPPORTED;

    char valid[8], lat[24], lh[4], lon[24], loh[4], sats[6];
    if (!field(s,valid_idx,valid,sizeof valid) || !valid[0]) return M5_GPS_BAD_FORMAT;
    if (gga ? valid[0]=='0' : valid[0]=='V') return M5_GPS_NO_FIX;
    if (gga ? (valid[0]<'1' || valid[0]>'8') : valid[0]!='A') return M5_GPS_BAD_FORMAT;
    if (!field(s,lat_idx,lat,sizeof lat) || !field(s,lh_idx,lh,sizeof lh) ||
        !field(s,lon_idx,lon,sizeof lon) || !field(s,loh_idx,loh,sizeof loh))
        return M5_GPS_BAD_FORMAT;
    M5_GPS_Fix_t fix = {0};
    if (!coordinate(lat,lh[0],true,&fix.latitude_deg) ||
        !coordinate(lon,loh[0],false,&fix.longitude_deg)) return M5_GPS_BAD_COORDINATES;
    if (gga) {
        if (field(s,7,sats,sizeof sats)) {
            unsigned n=0; bool ok=!!sats[0];
            for (const char *p=sats; *p; ++p) {
                if (*p<'0' || *p>'9') {ok=false;break;}
                n = n*10u+(unsigned)(*p-'0');
                if(n>255u) {ok=false;break;}
            }
            if(ok) fix.satellites=(uint8_t)n;
        }
    }
    *out = fix;
    return M5_GPS_VALID;
}
