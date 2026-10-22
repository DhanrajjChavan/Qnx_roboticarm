/*
 * Anti-aliased TrueType text (see gfx_font.h). Glyphs are rendered once by FreeType and cached.
 */
#include <stdlib.h>
#include <string.h>
#include <ft2build.h>
#include FT_FREETYPE_H
#include FT_MULTIPLE_MASTERS_H
#include "gfx_font.h"

#define CACHE_MAX 256           /* codepoints 0..255 are cached (ASCII + Latin-1: degree sign) */

typedef struct {
    int loaded;
    int w, h, left, top, adv;
    uint8_t *alpha;
} glyph_t;

struct gfx_font {
    FT_Face face;
    int ascent, height, tracking;
    glyph_t cache[CACHE_MAX];
};

static FT_Library lib;
static int lib_ok;

gfx_font_t *gfx_font_open(const char *path, int px, int weight)
{
    if (!lib_ok) {
        if (FT_Init_FreeType(&lib)) return NULL;
        lib_ok = 1;
    }
    gfx_font_t *f = calloc(1, sizeof(*f));
    if (!f) return NULL;
    if (FT_New_Face(lib, path, 0, &f->face)) { free(f); return NULL; }
    if (weight > 0 && FT_HAS_MULTIPLE_MASTERS(f->face)) {
        FT_MM_Var *mm = NULL;
        if (FT_Get_MM_Var(f->face, &mm) == 0) {
            FT_Fixed coords[16];
            FT_UInt n = mm->num_axis < 16 ? mm->num_axis : 16;
            for (FT_UInt i = 0; i < n; ++i) {
                coords[i] = mm->axis[i].def;
                if (mm->axis[i].tag == FT_MAKE_TAG('w', 'g', 'h', 't')) coords[i] = (FT_Fixed)weight << 16;
            }
            FT_Set_Var_Design_Coordinates(f->face, n, coords);
            FT_Done_MM_Var(lib, mm);
        }
    }
    FT_Set_Pixel_Sizes(f->face, 0, (FT_UInt)px);
    f->ascent = (int)(f->face->size->metrics.ascender >> 6);
    f->height = (int)(f->face->size->metrics.height >> 6);
    return f;
}

void gfx_font_close(gfx_font_t *f)
{
    if (!f) return;
    for (int i = 0; i < CACHE_MAX; ++i) free(f->cache[i].alpha);
    FT_Done_Face(f->face);
    free(f);
}

void gfx_font_tracking(gfx_font_t *f, int px) { if (f) f->tracking = px; }
int  gfx_font_height(gfx_font_t *f) { return f ? f->height : 0; }

static glyph_t *glyph(gfx_font_t *f, unsigned cp)
{
    if (cp >= CACHE_MAX) cp = '?';
    glyph_t *g = &f->cache[cp];
    if (g->loaded) return g;
    g->loaded = 1;
    if (FT_Load_Char(f->face, cp, FT_LOAD_RENDER | FT_LOAD_TARGET_LIGHT)) return g;
    FT_GlyphSlot s = f->face->glyph;
    g->w = (int)s->bitmap.width;
    g->h = (int)s->bitmap.rows;
    g->left = s->bitmap_left;
    g->top = s->bitmap_top;
    g->adv = (int)((s->advance.x + 32) >> 6);
    if (g->w > 0 && g->h > 0) {
        g->alpha = malloc((size_t)g->w * (size_t)g->h);
        if (g->alpha)
            for (int r = 0; r < g->h; ++r)
                memcpy(g->alpha + r * g->w, s->bitmap.buffer + r * s->bitmap.pitch, (size_t)g->w);
    }
    return g;
}

/* minimal UTF-8 decoder: 1 to 3 byte sequences */
static unsigned next_cp(const char **ps)
{
    const unsigned char *s = (const unsigned char *)*ps;
    unsigned cp = s[0];
    int n = 1;
    if (cp >= 0xE0 && s[1] && s[2]) { cp = ((cp & 0x0F) << 12) | ((s[1] & 0x3F) << 6) | (s[2] & 0x3F); n = 3; }
    else if (cp >= 0xC0 && s[1]) { cp = ((cp & 0x1F) << 6) | (s[1] & 0x3F); n = 2; }
    *ps += n;
    return cp;
}

static inline uint32_t blend(uint32_t dst, uint32_t src, unsigned a)
{
    unsigned ia = 255 - a;
    unsigned r = (((src >> 16) & 0xFF) * a + ((dst >> 16) & 0xFF) * ia) / 255;
    unsigned gg = (((src >> 8) & 0xFF) * a + ((dst >> 8) & 0xFF) * ia) / 255;
    unsigned b = ((src & 0xFF) * a + (dst & 0xFF) * ia) / 255;
    return 0xFF000000u | (r << 16) | (gg << 8) | b;
}

int gfx_font_text(gfx_t *g, gfx_font_t *f, int x, int y, const char *s, uint32_t color)
{
    if (!f) return x;
    int base = y + f->ascent;
    while (*s) {
        glyph_t *gl = glyph(f, next_cp(&s));
        if (gl->alpha) {
            int gx = x + gl->left, gy = base - gl->top;
            for (int r = 0; r < gl->h; ++r) {
                int py = gy + r;
                if (py < 0 || py >= g->h) continue;
                uint32_t *row = g->px + py * g->stride;
                const uint8_t *a = gl->alpha + r * gl->w;
                for (int c = 0; c < gl->w; ++c) {
                    int px = gx + c;
                    if (px < 0 || px >= g->w || !a[c]) continue;
                    row[px] = a[c] == 255 ? color : blend(row[px], color, a[c]);
                }
            }
        }
        x += gl->adv + f->tracking;
    }
    return x;
}

int gfx_font_width(gfx_font_t *f, const char *s)
{
    int w = 0;
    if (!f) return 0;
    while (*s) w += glyph(f, next_cp(&s))->adv + f->tracking;
    return w > 0 ? w - f->tracking : 0;
}
