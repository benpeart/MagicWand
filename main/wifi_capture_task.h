#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Start the Wi-Fi training-data capture task on Core 0.
 *
 * Uses the shared wifi_mgr connection and sends each capture (accepted or
 * rejected) to the capture server (data/wifi_capture_gestures.py) over one TCP
 * connection, or to the data-collection server when one is set
 * (collector_link.h): a JSON document (format 2) with the raw IMU readings, the
 * normalized 64x4 spell, and the firmware, IMU and settings that produced it.
 * See docs/training_and_deployment.md.
 */
void wifi_capture_task_start(void);

/**
 * @brief Connect to a TCP server on the local network, giving up after 2 s.
 * Returns the socket (blocking, 3 s send/receive timeouts) or -1.
 * Also used by raw_stream.
 */
int capture_connect(const char *host, uint16_t port);

/**
 * @brief The IMU's part number and firmware as JSON ({"part":..,"version":..,"build":..}),
 * read once; "" if the IMU didn't answer. Also used by collector_link.
 */
const char *wand_imu_ids_json(void);

#ifdef __cplusplus
}
#endif
