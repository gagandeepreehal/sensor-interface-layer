#ifndef SENSOR_INTERFACE_CUSTOM_H
#define SENSOR_INTERFACE_CUSTOM_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Callbacks are valid only during the source function call. Call emit on the
 * calling thread. fields is a UTF-8, comma-separated list of JSON object
 * members with no braces or "version" member (use "" for an empty list).
 * A nonzero callback result means continue. Return zero for EOF or shutdown
 * and a nonzero error code for failure. A source must not propagate C++
 * exceptions across this interface.
 */
typedef int (*sensor_interface_source_v1)(
    void* context,
    int (*running)(void* context),
    int (*emit)(void* context, const char* fields, const uint8_t* payload, size_t size));

#ifdef __cplusplus
}
#endif

#endif
