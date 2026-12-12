#pragma once

// WGS84 latitude/longitude -> UTM (transverse Mercator, k0 = 0.9996), northern
// hemisphere. The map data is all in zone 19N (see map_store.h), including
// lower western CT, which is just outside it; the projection stays accurate
// well past the zone edge.

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

void geo_utm_from_latlon(double lat_deg, double lon_deg, int zone,
                         double *easting_m, double *northing_m);

// Compares three reference points against independently computed values.
// true if every point is within 0.5 m.
bool geo_utm_selftest(void);

#ifdef __cplusplus
}
#endif
