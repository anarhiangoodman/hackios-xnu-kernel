#ifndef MINI_SCANOUT_FENCE_H
#define MINI_SCANOUT_FENCE_H
#include <stdint.h>
/* Single-context A840v2 sequence ring. Future/ambiguous sequence numbers are
 * refused before waiting; a difference of half the sequence space is invalid. */
static inline bool miniScanoutFenceIssued(uint32_t fence, uint32_t last)
{
    return fence != 0 && (int32_t)(last - fence) >= 0;
}
#endif
