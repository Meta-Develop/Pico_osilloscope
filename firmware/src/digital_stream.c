/**
 * digital_stream.c — Digital Stream Encoding Helpers
 */

#include "digital_stream.h"
#include "config.h"
#include "usb_comm.h"
#include <stddef.h>

uint32_t digital_stream_compress_edges(const uint32_t *snapshots,
                                       uint32_t sample_count,
                                       uint32_t *sample_offsets,
                                       uint32_t *edge_snapshots) {
    uint32_t edge_count;
    uint32_t previous_snapshot;

    if (snapshots == NULL || sample_count == 0 ||
        sample_offsets == NULL || edge_snapshots == NULL) {
        return 0;
    }

    edge_count = 1;
    previous_snapshot = snapshots[0];
    sample_offsets[0] = 0;
    edge_snapshots[0] = previous_snapshot;

    for (uint32_t sample_index = 1; sample_index < sample_count; sample_index++) {
        if (snapshots[sample_index] == previous_snapshot) {
            continue;
        }

        sample_offsets[edge_count] = sample_index;
        edge_snapshots[edge_count] = snapshots[sample_index];
        previous_snapshot = snapshots[sample_index];
        edge_count++;
    }

    return edge_count;
}

bool digital_stream_send_batches(uint8_t stream_mode,
                                 uint64_t start_time_ps,
                                 uint64_t sample_interval_ps,
                                 uint32_t pin_mask,
                                 const uint32_t *snapshots,
                                 uint32_t sample_count,
                                 uint32_t *sample_offsets,
                                 uint32_t *edge_snapshots) {
    if (sample_count == 0) {
        return true;
    }

    if (snapshots == NULL) {
        return false;
    }

    if (stream_mode == DIGITAL_STREAM_EDGE) {
        uint32_t edge_count = digital_stream_compress_edges(snapshots,
                                                            sample_count,
                                                            sample_offsets,
                                                            edge_snapshots);

        if (edge_count == 0) {
            return false;
        }

        return usb_comm_send_pin_edge_batches(start_time_ps,
                                              sample_interval_ps,
                                              pin_mask,
                                              sample_offsets,
                                              edge_snapshots,
                                              edge_count,
                                              sample_count);
    }

    if (stream_mode == DIGITAL_STREAM_PACKED) {
        return usb_comm_send_pin_packed_batches(start_time_ps,
                                                sample_interval_ps,
                                                pin_mask,
                                                snapshots,
                                                sample_count);
    }

    return usb_comm_send_pin_batches(start_time_ps,
                                     sample_interval_ps,
                                     pin_mask,
                                     snapshots,
                                     sample_count);
}
