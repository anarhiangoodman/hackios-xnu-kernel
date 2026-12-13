#ifndef MINI_SONGYUAN_SCANOUT_GEOMETRY_H
#define MINI_SONGYUAN_SCANOUT_GEOMETRY_H

#include <stdint.h>

struct SongyuanScanoutRect {
    uint32_t x, width, phaseX;
};

static inline bool
songyuanScanoutGeometry(uint32_t width, uint32_t height, uint32_t stride,
    uint32_t panelWidth, uint32_t panelHeight, SongyuanScanoutRect (&rects)[2],
    uint32_t &phaseY)
{
    if (width < 2 || height < 2 || panelWidth < 2 || (panelWidth & 1) ||
        panelHeight < 2 || width > 4096 || height > 4096 ||
        panelWidth > 4096 || panelHeight > 4096 || stride < width * 4 ||
        stride > 0xffffu || (stride & 15u)) {
        return false;
    }
    uint32_t halves[] = {width / 2, width - width / 2};
    uint32_t vertical = ((uint64_t)height << 21) / (uint64_t)panelHeight;
    for (unsigned i = 0; i < 2; i++) {
        uint32_t phase = ((uint64_t)halves[i] << 21) / (panelWidth / 2);
        if (phase == 0 || phase > 0xffffffu || vertical == 0 || vertical > 0xffffffu) {
            return false;
        }
        rects[i] = {i == 0 ? 0 : halves[0], halves[i], phase};
    }
    phaseY = vertical;
    return true;
}

#endif
