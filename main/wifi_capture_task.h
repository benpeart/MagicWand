#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Start the Wi-Fi training-data capture task on Core 0.
 *
 * Uses the shared wifi_mgr connection (no duplicate Wi-Fi/NVS init) and streams
 * each 64-sample, 4-channel normalized GestureWindow over a single buffered TCP
 * transfer to the Python receiver/2D visualizer.
 *
 * Wire format per TCP connection:
 *   # duration_ms=<ms>,total_arc_rad=<rad>,rms_scale_rad=<rad>\n
 *   idx,x_norm,z_norm,dx,dz\n
 *   0,<x>,<z>,<dx>,<dz>\n
 *   ... (64 rows total)
 */
void wifi_capture_task_start(void);

#ifdef __cplusplus
}
#endif
