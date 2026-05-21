/**
 * digital_stream.h — Digital Stream Encoding Helpers
 *
 * Shared helpers for raw, edge-compressed, and bit-packed GPIO streaming.
 */

#ifndef DIGITAL_STREAM_H
#define DIGITAL_STREAM_H

#include <stdbool.h>
#include <stdint.h>

uint32_t digital_stream_compress_edges(const uint32_t *snapshots,
                                       uint32_t sample_count,
                                       uint32_t *sample_offsets,
                                       uint32_t *edge_snapshots);

bool digital_stream_send_batches(uint8_t stream_mode,
                                 uint64_t start_time_ps,
                                 uint64_t sample_interval_ps,
                                 uint32_t pin_mask,
                                 const uint32_t *snapshots,
                                 uint32_t sample_count,
                                 uint32_t *sample_offsets,
                                 uint32_t *edge_snapshots);

#endif /* DIGITAL_STREAM_H */
