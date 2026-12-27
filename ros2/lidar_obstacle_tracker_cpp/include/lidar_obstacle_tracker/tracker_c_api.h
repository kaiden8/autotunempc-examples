#ifndef LIDAR_OBSTACLE_TRACKER_TRACKER_C_API_H_
#define LIDAR_OBSTACLE_TRACKER_TRACKER_C_API_H_

#ifdef __cplusplus
extern "C" {
#endif

typedef struct TrackerHandle TrackerHandle;

TrackerHandle* tracker_create(void);
void tracker_destroy(TrackerHandle* h);
void tracker_reset(TrackerHandle* h);
void tracker_set_self_mask(TrackerHandle* h, double mask_x, double mask_y);
void tracker_set_base_from_laser(
    TrackerHandle* h,
    double qx, double qy, double qz, double qw,
    double tx, double ty, double tz);

/* Returns number of published tracks (<= max_out).
 * out_xyrvv is packed [x, y, radius, vx, vy] * n.
 * static_ranges_out must have length n_rays; filled with masked ranges (inf = dropped).
 */
int tracker_process_scan(
    TrackerHandle* h,
    double stamp_s,
    int n_rays,
    const float* ranges,
    double angle_min,
    double angle_increment,
    double time_increment,
    double scan_time,
    double range_min,
    double range_max,
    double ox, double oy, double oz,
    double oqx, double oqy, double oqz, double oqw,
    double vx, double vy, double wz,
    int twist_valid,
    int max_out,
    double* out_xyrvv,
    float* static_ranges_out,
    int* out_n_clusters,
    int* out_n_tracks,
    int* out_n_merged);

/* Same as tracker_process_scan, plus confirmed tracks packed as
 * [id, x, y, radius, vx, vy, speed, p_moving, disp] * n_confirmed.
 * Returns published count. *out_n_confirmed is filled when non-null.
 */
int tracker_process_scan_ex(
    TrackerHandle* h,
    double stamp_s,
    int n_rays,
    const float* ranges,
    double angle_min,
    double angle_increment,
    double time_increment,
    double scan_time,
    double range_min,
    double range_max,
    double ox, double oy, double oz,
    double oqx, double oqy, double oqz, double oqw,
    double vx, double vy, double wz,
    int twist_valid,
    int max_out,
    double* out_xyrvv,
    float* static_ranges_out,
    int* out_n_clusters,
    int* out_n_tracks,
    int* out_n_merged,
    int max_confirmed,
    double* out_confirmed,
    int* out_n_confirmed);

#ifdef __cplusplus
}
#endif

#endif
