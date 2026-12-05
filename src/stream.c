#include "stream.h"
#include <stdlib.h>
#include <string.h>
#include "mode.h"

struct ssp_stream
{
    char *data;
    size_t size;
    size_t capacity;
};

ssp_stream *ssp_stream_realloc(ssp_stream *old, size_t new_size);

ssp_stream *ssp_stream_create(void) {
    ssp_stream *stream = malloc(sizeof(ssp_stream));
    if (!stream) return NULL;

    stream->data = malloc(sizeof(char) * SSP_STREAM_BASE_CAPACITY);
    stream->capacity = SSP_STREAM_BASE_CAPACITY;

    return stream;
}

int ssp_stream_write(ssp_stream *stream, char *data, size_t size) {
    if (!stream) goto error_with_mode;
    if (!stream->data) goto error_with_mode;
    if (!data) goto error_with_mode;
    if (size <= 0) goto error;
    
    if (stream->capacity < stream->size + size) {
        stream = ssp_stream_realloc(stream, (stream->capacity + size) * 2);
        if (!stream) goto error_with_mode;
    }

    size_t written = 0;
    for (size_t i = 0; i < size; i++) {
        size_t stream_idx = stream->size + 1;

        stream->data[stream_idx] = data[i];
        stream->size++;
        written++;
    }

    return written;

error_with_mode:
    ssp_mode_set(SSP_MODE_ERROR);

error:
    return 0;
}

int ssp_stream_read(ssp_stream* stream, char *out_buffer, size_t out_buffer_size) {
    if (!stream) goto error_with_mode;
    if (!stream->data) goto error_with_mode;
    if (!out_buffer) goto error;
    if (out_buffer_size <= 0) goto error;

    size_t read_count = 0;
    for (size_t i = 0; i < out_buffer_size; i++) {
        if (!stream->data[i]) break;

        out_buffer[i] = stream->data[i];
        read_count++;
    }

    return read_count;

error_with_mode:
    ssp_mode_set(SSP_MODE_ERROR);

error:
    return 0;
}

ssp_stream *ssp_stream_realloc(ssp_stream *stream, size_t new_size) {
    if (!stream) return NULL;
    if (new_size <= 0) return NULL;

    ssp_stream *new_stream = malloc(sizeof(ssp_stream));
    if (!new_stream->data) return NULL;

    new_stream->data = malloc(new_size);
    if (!new_stream->data) return NULL;

    memcpy(new_stream->data, stream->data, stream->size);

    new_stream->capacity = new_size;
    new_stream->size = stream->size;

    free(stream->data);
    free(stream);

    return new_stream;
}
