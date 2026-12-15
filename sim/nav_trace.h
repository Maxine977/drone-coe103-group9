#ifndef G9_HOST_NAV_TRACE_H
#define G9_HOST_NAV_TRACE_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
/* Host-only observation API. None of this file is included in the STM32 build. */
enum { G9_TRACE_PREDICT=1,G9_TRACE_EXTERNAL=2,G9_TRACE_OBSERVE=3,G9_TRACE_FUSE_BEFORE=4,G9_TRACE_FUSE_AFTER=5 };
enum { G9_TRACE_OBJECT_BYTES=2768,G9_TRACE_OPTICAL_BYTES=32,G9_TRACE_RECORD_BYTES=5620 };
typedef struct {
    uint32_t object_bytes,x_offset,y_offset,replay_offset,inputs,positions,replays;
} G9_NavTraceInfo;
typedef void (*G9_NavTraceCallback)(void*,unsigned,const void*,const void*,unsigned,unsigned,const G9_NavTraceInfo*);
void G9_HostSetNavTrace(G9_NavTraceCallback callback,void* context);
typedef struct {
    uint32_t now,ordinal,accepted,inputs,positions,replays,object_bytes,optical_bytes,x_offset,y_offset,replay_offset,parent,version;
    uint8_t before[G9_TRACE_OBJECT_BYTES],optical[G9_TRACE_OPTICAL_BYTES],after[G9_TRACE_OBJECT_BYTES];
} G9_NavTraceRecord;
#ifdef __cplusplus
}
#endif
#endif
