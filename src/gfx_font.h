/*
 * Anti-aliased TrueType text for the on-screen UI, rendered with FreeType (libfreetype on the Pi).
 * Fonts live in /data/home/qnxuser/fonts (Oxanium, IBM Plex Mono / Sans Condensed, SIL OFL).
 */
#ifndef GFX_FONT_H
#define GFX_FONT_H

#include "gfx.h"

typedef struct gfx_font gfx_font_t;

/* px = pixel size; weight = value for a variable font's "wght" axis (e.g. 700), 0 = the font's default */
gfx_font_t *gfx_font_open(const char *path, int px, int weight);
void        gfx_font_close(gfx_font_t *f);

/* y is the TOP of the line box. UTF-8 text (the degree sign works). Returns the x after the text. */
int gfx_font_text(gfx_t *g, gfx_font_t *f, int x, int y, const char *utf8, uint32_t color);
int gfx_font_width(gfx_font_t *f, const char *utf8);
int gfx_font_height(gfx_font_t *f);     /* recommended line height */

/* letter-spacing in pixels, added after every character (for uppercase labels) */
void gfx_font_tracking(gfx_font_t *f, int px);

#endif
