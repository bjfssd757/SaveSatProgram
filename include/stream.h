#ifndef SSP_STREAM_H
#define SSP_STREAM_H

#include <stddef.h>

#define SSP_STREAM_BASE_CAPACITY 10

typedef struct ssp_stream ssp_stream;

ssp_stream *ssp_stream_create(void);

// return count of wrotten bytes
int ssp_stream_write(ssp_stream *stream, char *data, size_t size);
// return count of read bytes
int ssp_stream_read(ssp_stream* stream, char *out_buffer, size_t out_buffer_size);

#endif // SSP_STREAM_H