/*
 * Minimal software drawing into a 32-bit pixel buffer (QNX Screen window buffer, RGBX8888).
 * Used by the on-screen UI for the 7" HDMI display. Everything is clipped to the buffer.
 */
#ifndef GFX_H
#define GFX_H

#include <stdint.h>

typedef struct {
    uint32_t *px;       /* first pixel */
    int w, h;           /* drawable size */
    int stride;         /* pixels per row */
} gfx_t;

#define GFX_RGB(r, g, b) ((uint32_t)0xFF000000u | ((uint32_t)(r) << 16) | ((uint32_t)(g) << 8) | (uint32_t)(b))

void gfx_fill(gfx_t *g, int x, int y, int w, int h, uint32_t c);
void gfx_frame(gfx_t *g, int x, int y, int w, int h, int t, uint32_t c);   /* outline, t px thick */
void gfx_line(gfx_t *g, int x0, int y0, int x1, int y1, int t, uint32_t c); /* t px square brush */
void gfx_disc(gfx_t *g, int cx, int cy, int r, uint32_t c);
void gfx_ring(gfx_t *g, int cx, int cy, int r, int t, uint32_t c);
void gfx_dim(gfx_t *g, int x, int y, int w, int h, int keep);   /* darken: keep = 0..255 of the brightness */

/* 5x7 font, cell = 6*scale x 8*scale. Returns the x after the text. '`' draws a degree sign. */
int  gfx_text(gfx_t *g, int x, int y, const char *s, int scale, uint32_t c);
int  gfx_text_w(const char *s, int scale);

#endif
