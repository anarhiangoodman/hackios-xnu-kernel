#ifndef MINI_SCANOUT_PAGES_H
#define MINI_SCANOUT_PAGES_H
#include <stdint.h>
/* Native display uses 4 KiB SMMU pages even when XNU pages are larger.
 * Reject overflow, misalignment and a short physical segment before exposing it.
 * Caller owns/pins the descriptor throughout display retirement. */
static inline bool miniScanoutPageRange(uint64_t offset, uint64_t bytes, uint64_t length,
    uint32_t capacity, uint32_t *count)
{
    if (!count) return false;
    *count=0;
    if (!bytes || ((offset|bytes)&4095u) || offset>length || bytes>length-offset ||
        bytes/4096u>capacity || bytes/4096u>UINT32_MAX) return false;
    *count=(uint32_t)(bytes/4096u);
    return true;
}
static inline bool miniScanoutPhysicalPage(uint64_t pa, uint64_t run)
{
    return pa!=0 && !(pa&4095u) && pa< (1ULL<<40) && run>=4096u;
}
#endif
