#ifndef FX_COLOR_H_
#define FX_COLOR_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * Colour fields for LED displays: a fixed colour or an animated effect -
 * parsed from, and formatted to, a short string, and calculated pixel by
 * pixel. Plain C99 with no OS or hardware dependencies (libc only), meant to
 * be copied into other projects together with fx_color.c.
 *
 * String syntax - "#rrggbb" (shorter is fine, missing digits are 0: "#f" is
 * 0xf00000) or an effect, "<effect>[:<speed>[:<palette>[:<scale>]]]":
 *
 *   "plasma"    moving waves of colour ("rainbow" is the old name)
 *   "stripes"   diagonal, scrolling - a barber pole
 *   "wave"      horizontal bands waving like a flag
 *   "scroll"    vertical bands sliding sideways
 *   "cycle"     one colour for the whole display, blending round the palette
 *   "fade"      each palette colour in turn, fading in from black and out
 *   "fire"      flickering red/yellow/white rising from the bottom
 *   "sparkle"   every pixel twinkling - fading in and out in a random colour,
 *               at its own time
 *   "ripple"    rings spreading from the centre
 *   "gradient"  a still diagonal rainbow
 *
 * An empty part takes its default:
 * - <speed> (1-FXC_SPEED_MAX, default per effect - none for "gradient") is how
 *   far it moves per frame.
 * - <palette> (up to FXC_PALETTE_MAX of k r g y b m c w - black, red, green,
 *   yellow, blue, magenta, cyan, white) the colours it blends between, in
 *   order and in equal shares, as a loop - "fire": a ramp, coldest first -
 *   repeats allowed (default: the six colours of the wheel; for "fire" "kryw",
 *   coldest to hottest; for "sparkle" the wheel and white). Each letter may
 *   be followed by a digit 0-9, that colour's brightness, 0% to 90% - none
 *   is 100%: "r5b" blends half-bright red and full blue. Brightness is
 *   as it looks, like "#808080" - gamma is applied after.
 * - <scale> (1-FXC_SCALE_MAX, default FXC_SCALE_DEFAULT) the pattern's size,
 *   larger stretching it.
 * E.g. "ripple:4:rb", "plasma::cg:16", "fire:::4".
 *
 * Colours and blends go through gamma 2 to 8-bit channels (see FXC_RGB24()),
 * so a blend looks even; what the display makes of them - how many bits it
 * keeps, in what layout - is up to the fxc_pack_fn the caller passes.
 *
 * Use: parse once (fxc_parse()), then per frame fxc_paint_init(), per row
 * fxc_paint_row(), and per pixel fxc_paint_at().
 */

#define FXC_PALETTE_MAX   8
#define FXC_SPEED_MAX     32
#define FXC_SCALE_MAX     32
/* The pattern's size as the effects were designed. */
#define FXC_SCALE_DEFAULT 8
/* Entries of the lookup table fxc_paint_init() fills. */
#define FXC_LUT_LEN       256
/* The longest fxc_format() output - with its NUL. */
#define FXC_FORMAT_LEN    32

enum fxc_effect {
	FXC_NONE, /* one fixed colour, see fxc_color's rgb */
	FXC_PLASMA,
	FXC_STRIPES,
	FXC_WAVE,
	FXC_SCROLL,
	FXC_CYCLE,
	FXC_FADE,
	FXC_FIRE,
	FXC_SPARKLE,
	FXC_RIPPLE,
	FXC_GRADIENT,
};

/* A parsed colour field. */
struct fxc_color {
	enum fxc_effect effect;
	/* Effects only: per-frame step, 1-FXC_SPEED_MAX (0 for a static one). */
	uint8_t speed;
	/* Effects only: the colours to use, in order (palette_len 0: the
	 * effect's own) - see FXC_PAL_COLOR()/FXC_PAL_DIM() - and the pattern's size, 1-FXC_SCALE_MAX
	 * (FXC_SCALE_DEFAULT: as designed, larger: stretched). */
	uint8_t palette[FXC_PALETTE_MAX];
	uint8_t palette_len;
	uint8_t scale;
	/* FXC_NONE only: 0xRRGGBB. */
	uint32_t rgb;
};

/* A palette entry: bits 0-2 the colour (bit 0 red, 1 green, 2 blue), bits 3-6
 * how many 10ths below full brightness it is - 0 for 100% (so a plain 3-bit
 * colour is a full-brightness entry), 1 for 90% ... 10 for 0%. */
#define FXC_PAL_COLOR(e) ((e) & 7)
#define FXC_PAL_DIM(e)   (((e) >> 3) & 15)

/* A fixed colour, 0xRRGGBB: struct fxc_color c = FXC_SOLID(0xff0000); */
#define FXC_SOLID(v) { .effect = FXC_NONE, .rgb = (v) }

/* Colours on their way to the display: 8 bits per channel, red in bits 0-7,
 * green 8-15, blue 16-23 - gamma-corrected (see fxc_gamma8()), so linear in
 * light. */
#define FXC_RGB24(r, g, b) ((uint32_t)(r) | ((uint32_t)(g) << 8) | ((uint32_t)(b) << 16))

/* Gamma 2 - (v / 255)^2, close enough to the usual 2.2 - so "#808080" (or
 * halfway through a blend) looks like about half brightness, not barely
 * dimmer than full. Computed, not a table: flash is tight. */
static inline uint8_t fxc_gamma8(uint8_t v)
{
	return (uint8_t)((v * v + 254) / 255);
}

/* Parses `s` (the syntax above, no surrounding spaces) into `out`. False -
 * `out` untouched - if it isn't one. */
bool fxc_parse(const char *s, struct fxc_color *out);

/* The inverse of fxc_parse(), into `buf` (FXC_FORMAT_LEN is always enough):
 * an effect's parts only as far as one isn't its default. */
void fxc_format(const struct fxc_color *c, char *buf, size_t buf_len);

/* Whether the colour changes from frame to frame (an effect with a speed) -
 * if not, one fxc_paint_init() serves every frame. */
bool fxc_moves(const struct fxc_color *c);

/* A pixel's own 0xRRGGBB (not an effect) as the display's colour, gamma
 * applied: FXC_RGB24() form. */
uint32_t fxc_rgb24(uint32_t rgb);

/* What fxc_paint_at() returns for a colour, built from FXC_RGB24() form by
 * this - a display's own pixel format (bit planes, RGB565, ...), up to 64
 * bits of it. Called while a lookup table is built, never per pixel, so it
 * can be slow; the identity (return rgb24) is fine too. */
typedef uint64_t (*fxc_pack_fn)(uint32_t rgb24, void *ctx);

/* A colour field for the frame being drawn. Opaque in spirit; on the
 * caller's stack or in static memory, nothing to free. */
struct fxc_paint {
	enum fxc_effect effect;
	uint64_t uniform;
	const uint64_t *lut;
	uint32_t t;
	const uint8_t *pal;
	uint8_t n;
	uint16_t zoom;
	uint16_t width;
	uint16_t height;
	int sy;
	int row;
};

/* Prepares `c` for the frame `frame` (counted by the caller, one per
 * animation step) on a `width` x `height` display. `lut` is
 * FXC_LUT_LEN entries of the caller's memory, kept as long as `p` is
 * used - separate for every colour field in use at once. Every colour
 * the effect can produce goes through `pack` (NULL: identity) here, so
 * fxc_paint_at() returns packed values. */
void fxc_paint_init(struct fxc_paint *p, const struct fxc_color *c, uint32_t frame,
		    uint16_t width, uint16_t height, uint64_t *lut, fxc_pack_fn pack, void *ctx);

/* The part of an effect that only depends on the row - call once per row
 * before fxc_paint_at() for any pixel of it. */
void fxc_paint_row(struct fxc_paint *p, int y);

/* Pixel (x, y) of an effect (not FXC_NONE) in `p`'s colour - see
 * fxc_paint_at(). */
uint64_t fxc_effect_at(const struct fxc_paint *p, int x, int y);

/* Pixel (x, y) in `p`'s colour, as `pack` made it. A fixed colour is
 * answered right here, inline. */
static inline uint64_t fxc_paint_at(const struct fxc_paint *p, int x, int y)
{
	return p->effect == FXC_NONE ? p->uniform : fxc_effect_at(p, x, y);
}

#endif /* FX_COLOR_H_ */
