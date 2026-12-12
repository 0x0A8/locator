#include "geo_utm.h"

#include <math.h>

// Krüger series to n^4 (Karney 2011 / Wikipedia "Universal Transverse
// Mercator coordinate system" form). Millimeter accuracy within several
// degrees of the central meridian.

#define WGS84_A     6378137.0
#define WGS84_F     (1.0 / 298.257223563)
#define UTM_K0      0.9996
#define UTM_E0      500000.0

void geo_utm_from_latlon(double lat_deg, double lon_deg, int zone,
                         double *easting_m, double *northing_m)
{
    const double f = WGS84_F;
    const double n = f / (2.0 - f);
    const double n2 = n * n, n3 = n2 * n, n4 = n3 * n;
    const double e = sqrt(f * (2.0 - f));
    const double A = WGS84_A / (1.0 + n) * (1.0 + n2 / 4.0 + n4 / 64.0);
    const double alpha[4] = {
        n / 2.0 - 2.0 * n2 / 3.0 + 5.0 * n3 / 16.0 + 41.0 * n4 / 180.0,
        13.0 * n2 / 48.0 - 3.0 * n3 / 5.0 + 557.0 * n4 / 1440.0,
        61.0 * n3 / 240.0 - 103.0 * n4 / 140.0,
        49561.0 * n4 / 161280.0,
    };

    const double phi = lat_deg * (M_PI / 180.0);
    const double lam0 = (zone * 6.0 - 183.0) * (M_PI / 180.0);
    const double dlam = lon_deg * (M_PI / 180.0) - lam0;

    const double s = sin(phi);
    const double t = sinh(atanh(s) - e * atanh(e * s));
    const double xi = atan2(t, cos(dlam));
    const double eta = atanh(sin(dlam) / sqrt(1.0 + t * t));

    double sum_e = eta, sum_n = xi;
    for (int j = 1; j <= 4; j++) {
        sum_e += alpha[j - 1] * cos(2.0 * j * xi) * sinh(2.0 * j * eta);
        sum_n += alpha[j - 1] * sin(2.0 * j * xi) * cosh(2.0 * j * eta);
    }
    *easting_m = UTM_E0 + UTM_K0 * A * sum_e;
    *northing_m = UTM_K0 * A * sum_n;
}

bool geo_utm_selftest(void)
{
    // Reference values, zone 19N, computed independently with the Snyder
    // (USGS Professional Paper 1395) series, not this code:
    //   Boston Common    (42.3550, -71.0656) -> E 329882.573  N 4691259.130
    //   Fairfield County (41.1400, -73.4200) -> E 129008.975  N 4563723.050
    //   Mt Washington    (44.2706, -71.3033) -> E 316175.000  N 4904508.426
    static const struct { double lat, lon, e, n; } ref[] = {
        { 42.3550, -71.0656, 329882.573, 4691259.130 },
        { 41.1400, -73.4200, 129008.975, 4563723.050 },
        { 44.2706, -71.3033, 316175.000, 4904508.426 },
    };
    for (int i = 0; i < (int)(sizeof(ref) / sizeof(ref[0])); i++) {
        double e, n;
        geo_utm_from_latlon(ref[i].lat, ref[i].lon, 19, &e, &n);
        if (fabs(e - ref[i].e) > 0.5 || fabs(n - ref[i].n) > 0.5) {
            return false;
        }
    }
    return true;
}
