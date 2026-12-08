#include "fx_color.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef MIN
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#endif
#ifndef MAX
#define MAX(a, b) ((a) > (b) ? (a) : (b))
#endif
#define CLAMP_(v, lo, hi) ((v) < (lo) ? (lo) : (v) > (hi) ? (hi) : (v))
#define ARRAY_LEN(a)      (sizeof(a) / sizeof((a)[0]))

/* --- string syntax --- */

static const struct {
	const char *name;
	enum fxc_effect effect;
	/* How far it moves per frame, by default - 0 for one that doesn't move
	 * (and takes no speed). */
	uint8_t speed;
} effects[] = {
	{ "plasma", FXC_PLASMA, 2 },
	/* What "plasma" used to be called - still read from stored configs,
	 * stored as "plasma" from then on (the first name is what's
	 * stored). */
	{ "rainbow", FXC_PLASMA, 2 },
	{ "stripes", FXC_STRIPES, 4 },
	{ "wave", FXC_WAVE, 4 },
	{ "scroll", FXC_SCROLL, 3 },
	{ "cycle", FXC_CYCLE, 3 },
	{ "fade", FXC_FADE, 2 },
	{ "fire", FXC_FIRE, 4 },
	{ "sparkle", FXC_SPARKLE, 4 },
	{ "ripple", FXC_RIPPLE, 4 },
	{ "gradient", FXC_GRADIENT, 0 },
};

/* Palette letters, the fully saturated colours (and black, white) - in
 * 3-bit form, bit 0 red, bit 1 green, bit 2 blue. Each may be followed by a
 * digit 0-9, its brightness 0-90% - kept in the palette entry's upper bits
 * as the 10ths missing from full (see FXC_PAL_DIM()), so 0 is full. */
static const char palette_letters[] = "krgybmcw";

/* The next `sep`-separated field of `*s` into `out` (trimmed of spaces),
 * advancing `*s` past it and its separator - NULL once there's no more. An
 * empty `out` for an empty field or none left. False if it doesn't fit. */
static bool next_field(const char **s, char sep, char *out, size_t out_len)
{
	out[0] = '\0';
	if (*s == NULL) {
		return true;
	}

	const char *end = strchr(*s, sep);
	size_t len = end ? (size_t)(end - *s) : strlen(*s);
	const char *start = *s;

	*s = end ? end + 1 : NULL;

	while (len > 0 && *start == ' ') {
		start++;
		len--;
	}
	while (len > 0 && start[len - 1] == ' ') {
		len--;
	}
	if (len >= out_len) {
		return false;
	}
	memcpy(out, start, len);
	out[len] = '\0';
	return true;
}

/* A plain decimal number in min..max - false for anything else. */
static bool parse_num(const char *s, long min, long max, long *out)
{
	char *end;
	long v = strtol(s, &end, 10);

	if (end == s || *end != '\0' || v < min || v > max) {
		return false;
	}
	*out = v;
	return true;
}

/* "<effect>[:<speed>[:<palette>[:<scale>]]]" - one of `effects`, speed
 * 1-FXC_SPEED_MAX (none for a static one), palette up to FXC_PALETTE_MAX of
 * `palette_letters`, scale 1-FXC_SCALE_MAX, an empty part its default - or
 * "#" and up to 6 hex digits, 2 per channel, r then g then b - missing digits
 * are 0, same as nodem-esp32's "#iled" colours ("#f" is 0xf00000). */
bool fxc_parse(const char *s, struct fxc_color *out)
{
	if (s[0] != '#') {
		char name[12], speed[4], palette[2 * FXC_PALETTE_MAX + 1], scale[4];

		if (!next_field(&s, ':', name, sizeof(name)) ||
		    !next_field(&s, ':', speed, sizeof(speed)) ||
		    !next_field(&s, ':', palette, sizeof(palette)) ||
		    !next_field(&s, ':', scale, sizeof(scale)) || s != NULL) {
			return false;
		}

		size_t i;

		for (i = 0; i < ARRAY_LEN(effects); i++) {
			if (strcmp(name, effects[i].name) == 0) {
				break;
			}
		}
		if (i == ARRAY_LEN(effects)) {
			return false;
		}

		struct fxc_color c = {
			.effect = effects[i].effect,
			.speed = effects[i].speed,
			.scale = FXC_SCALE_DEFAULT,
		};
		long v;

		if (speed[0] != '\0') {
			if (effects[i].speed == 0 || !parse_num(speed, 1, FXC_SPEED_MAX, &v)) {
				return false;
			}
			c.speed = v;
		}
		for (const char *l = palette; *l;) {
			const char *at = strchr(palette_letters, *l);

			if (!at || c.palette_len == FXC_PALETTE_MAX) {
				return false;
			}

			uint8_t entry = at - palette_letters;

			l++;
			if (*l >= '0' && *l <= '9') {
				entry |= (10 - (*l - '0')) << 3;
				l++;
			}
			c.palette[c.palette_len++] = entry;
		}
		if (scale[0] != '\0') {
			if (!parse_num(scale, 1, FXC_SCALE_MAX, &v)) {
				return false;
			}
			c.scale = v;
		}
		*out = c;
		return true;
	}
	if (strlen(s) > 7) {
		return false;
	}

	uint32_t v = 0;
	size_t n = 0;

	for (s++; *s; s++, n++) {
		char ch = *s;
		uint32_t d;

		if (ch >= '0' && ch <= '9') {
			d = ch - '0';
		} else if (ch >= 'a' && ch <= 'f') {
			d = ch - 'a' + 10;
		} else if (ch >= 'A' && ch <= 'F') {
			d = ch - 'A' + 10;
		} else {
			return false;
		}
		v |= d << (20 - 4 * n);
	}
	*out = (struct fxc_color){ .effect = FXC_NONE, .rgb = v };
	return true;
}

/* The inverse of fxc_parse() - an effect's parts only as far as one
 * isn't its default (an earlier part empty if it is, but a later one
 * isn't: "plasma::cg"). */
void fxc_format(const struct fxc_color *c, char *buf, size_t buf_len)
{
	if (c->effect == FXC_NONE) {
		snprintf(buf, buf_len, "#%06x", (unsigned int)c->rgb);
		return;
	}
	for (size_t i = 0; i < ARRAY_LEN(effects); i++) {
		if (effects[i].effect != c->effect) {
			continue;
		}

		char speed[4] = "", palette[2 * FXC_PALETTE_MAX + 1] = "", scale[4] = "";

		if (c->speed != effects[i].speed) {
			snprintf(speed, sizeof(speed), "%u", c->speed);
		}
		size_t k = 0;

		for (size_t j = 0; j < c->palette_len; j++) {
			uint8_t entry = c->palette[j];

			palette[k++] = palette_letters[FXC_PAL_COLOR(entry)];
			if (FXC_PAL_DIM(entry)) {
				palette[k++] = '0' + (10 - FXC_PAL_DIM(entry));
			}
		}
		palette[k] = '\0';
		if (c->scale != FXC_SCALE_DEFAULT) {
			snprintf(scale, sizeof(scale), "%u", c->scale);
		}

		if (scale[0]) {
			snprintf(buf, buf_len, "%s:%s:%s:%s", effects[i].name, speed, palette, scale);
		} else if (palette[0]) {
			snprintf(buf, buf_len, "%s:%s:%s", effects[i].name, speed, palette);
		} else if (speed[0]) {
			snprintf(buf, buf_len, "%s:%s", effects[i].name, speed);
		} else {
			snprintf(buf, buf_len, "%s", effects[i].name);
		}
		return;
	}
	if (buf_len) {
		buf[0] = '\0';
	}
}

bool fxc_moves(const struct fxc_color *c)
{
	return c->effect != FXC_NONE && c->speed != 0;
}

/* --- colour calculation --- */

uint32_t fxc_rgb24(uint32_t rgb)
{
	return FXC_RGB24(fxc_gamma8(rgb >> 16), fxc_gamma8(rgb >> 8), fxc_gamma8(rgb));
}

/* sin() over a quarter wave, 64 steps to it, scaled to +-127. */
static const int8_t sin_quarter[65] = {
	0,   3,   6,   9,   12,  16,  19,  22,  25,  28,  31,  34,  37,  40,  43,  46,  49,
	51,  54,  57,  60,  63,  65,  68,  71,  73,  76,  78,  81,  83,  85,  88,  90,  92,
	94,  96,  98,  100, 102, 104, 106, 107, 109, 111, 112, 113, 115, 116, 117, 118, 120,
	121, 122, 122, 123, 124, 125, 125, 126, 126, 126, 127, 127, 127, 127,
};

/* sin(a * 2pi / 256) * 127. */
static int sin8(uint8_t a)
{
	uint8_t i = a & 63;

	switch (a >> 6) {
	case 0:
		return sin_quarter[i];
	case 1:
		return sin_quarter[64 - i];
	case 2:
		return -sin_quarter[i];
	default:
		return -sin_quarter[64 - i];
	}
}

/* The effects' own palettes: the fully saturated colours around the
 * colour wheel (red, yellow, green, cyan, blue, magenta) for most, black to
 * white by heat for fire, the wheel and white for sparkle. */
static const uint8_t wheel[] = { 0x1, 0x3, 0x2, 0x6, 0x4, 0x5 };
static const uint8_t fire_heat[] = { 0x0, 0x1, 0x3, 0x7 };
static const uint8_t sparkle_pool[] = { 0x1, 0x3, 0x2, 0x6, 0x4, 0x5, 0x7 };

static void effect_palette(const struct fxc_color *c, const uint8_t **pal, uint8_t *n)
{
	if (c->palette_len) {
		*pal = c->palette;
		*n = c->palette_len;
	} else if (c->effect == FXC_FIRE) {
		*pal = fire_heat;
		*n = ARRAY_LEN(fire_heat);
	} else if (c->effect == FXC_SPARKLE) {
		*pal = sparkle_pool;
		*n = ARRAY_LEN(sparkle_pool);
	} else {
		*pal = wheel;
		*n = ARRAY_LEN(wheel);
	}
}

/* A cheap integer hash (lowbias32) - fire and sparkle's randomness,
 * repeatable for the same inputs, so they need no per-pixel state. */
static inline uint32_t hash3(uint32_t x, uint32_t y, uint32_t z)
{
	uint32_t h = x * 0x9E3779B1u ^ y * 0x85EBCA77u ^ z * 0xC2B2AE3Du;

	h ^= h >> 16;
	h *= 0x7feb352du;
	h ^= h >> 15;
	h *= 0x846ca68bu;
	h ^= h >> 16;
	return h;
}

/* A palette entry's channel `ch` in 8 bits: off or full, scaled by the
 * entry's brightness. */
static inline int entry_channel(uint8_t e, int ch)
{
	return (e >> ch) & 1 ? 255 * (10 - FXC_PAL_DIM(e)) / 10 : 0;
}

/* Palette entries `c0` -> `c1` (each channel off or at the entry's
 * brightness), `f` of 256 of the way, at `level` of 128 brightness - blended
 * per channel in 8 bits, then through gamma, so the steps in between look
 * even. */
static inline uint32_t blend(uint8_t c0, uint8_t c1, uint8_t f, uint8_t level)
{
	uint8_t out[3];

	for (int ch = 0; ch < 3; ch++) {
		int a = entry_channel(c0, ch);
		int b = entry_channel(c1, ch);
		int v = (a * (256 - f) + b * f) >> 8;

		out[ch] = fxc_gamma8((v * level) >> 7);
	}
	return FXC_RGB24(out[0], out[1], out[2]);
}

/* A 0-255 value going once round - a hue - to the palette as a closed
 * loop of colour stops: the last one blends back into the first. */
static inline uint32_t pick(const struct fxc_paint *p, uint8_t v)
{
	unsigned int pos = v * p->n;
	unsigned int i = pos >> 8;

	return blend(p->pal[i], p->pal[(i + 1) % p->n], pos & 0xff, 128);
}

/* A 0-255 value from one end to the other - a heat - to the palette as an
 * open ramp of colour stops, first to last. */
static inline uint32_t pick_ramp(const struct fxc_paint *p, uint8_t v)
{
	if (p->n == 1) {
		return blend(p->pal[0], p->pal[0], 0, 128);
	}

	unsigned int pos = v * (p->n - 1);
	unsigned int i = pos >> 8;

	return blend(p->pal[i], p->pal[MIN(i + 1, p->n - 1u)], pos & 0xff, 128);
}

#define SPARKLE_STEPS 32

/* "sparkle"'s twinkle: brightness, of 128, `step` of SPARKLE_STEPS into
 * one - half a sine wave. */
static inline uint8_t sparkle_level(int step)
{
	return (sin8(step * (128 / SPARKLE_STEPS)) * 128) / 127;
}

static uint64_t identity_pack(uint32_t rgb24, void *ctx)
{
	(void)ctx;
	return rgb24;
}

void fxc_paint_init(struct fxc_paint *p, const struct fxc_color *c, uint32_t frame,
		    uint16_t width, uint16_t height, uint64_t *lut, fxc_pack_fn pack, void *ctx)
{
	if (!pack) {
		pack = identity_pack;
	}
	*p = (struct fxc_paint){
		.effect = c->effect,
		.t = frame * c->speed,
		.zoom = c->scale ? (FXC_SCALE_DEFAULT << 8) / c->scale : 256,
		.lut = lut,
		.width = width,
		.height = height,
	};

	effect_palette(c, &p->pal, &p->n);

	uint8_t ph = p->t;

	switch (c->effect) {
	case FXC_NONE:
		p->uniform = pack(fxc_rgb24(c->rgb), ctx);
		break;
	case FXC_CYCLE:
		/* Blending all the way round the palette. */
		p->uniform = pack(pick(p, ph), ctx);
		break;
	case FXC_FADE: {
		/* Each palette colour in turn, fading in from black and out
		 * again - half a sine wave of brightness per colour, 0 right
		 * where the next one takes over. */
		unsigned int pos = ph * p->n;
		uint8_t i = pos >> 8;
		int env = sin8((pos & 0xff) >> 1);

		p->uniform = pack(blend(p->pal[i], p->pal[i], 0, (env * 128) / 127), ctx);
		break;
	}
	case FXC_SPARKLE:
		for (int i = 0; i < p->n; i++) {
			for (int step = 0; step < SPARKLE_STEPS; step++) {
				lut[i * SPARKLE_STEPS + step] = pack(
					blend(p->pal[i], p->pal[i], 0, sparkle_level(step)), ctx);
			}
		}
		break;
	case FXC_FIRE:
		for (int v = 0; v < 256; v++) {
			lut[v] = pack(pick_ramp(p, v), ctx);
		}
		break;
	default:
		for (int v = 0; v < 256; v++) {
			lut[v] = pack(pick(p, v), ctx);
		}
		break;
	}
}

static inline int zoomed(const struct fxc_paint *p, int v)
{
	return (v * p->zoom) >> 8;
}

void fxc_paint_row(struct fxc_paint *p, int y)
{
	uint8_t ph = p->t;

	p->sy = zoomed(p, y);
	switch (p->effect) {
	case FXC_PLASMA:
		p->row = sin8(p->sy * 7 - 2 * ph);
		break;
	case FXC_FIRE:
		/* Rows up from the bottom - in pixels, it fades by those. */
		p->row = p->height - 1 - y;
		break;
	case FXC_RIPPLE:
		p->row = zoomed(p, abs(y - p->height / 2));
		break;
	default:
		p->row = 0;
		break;
	}
}

/* Pixel (x, y) of the display in effect `p`'s colour - every effect blends
 * between its palette's colours (see pick(), fxc_paint_init()), so they're
 * gradients as fine as the display's colour depth. */
uint64_t fxc_effect_at(const struct fxc_paint *p, int x, int y)
{
	(void)y;

	uint8_t ph = p->t;
	/* In pattern coordinates - <scale> stretches or shrinks it. */
	int sx = zoomed(p, x);
	int sy = p->sy;

	switch (p->effect) {
	case FXC_PLASMA: {
		/* Plasma: a few sine waves over x, y and x + y, each drifting
		 * with the phase, summed and taken as a hue. */
		int v = sin8(sx * 5 + ph) + p->row + sin8((sx + sy) * 4 + ph);

		return p->lut[(uint8_t)((v >> 1) + ph)];
	}
	case FXC_STRIPES:
		/* Diagonal bands moving along themselves - a barber pole. */
		return p->lut[(uint8_t)((sx + sy) * 8 - ph)];
	case FXC_WAVE:
		/* Horizontal bands, bent up and down by a sine wave running
		 * along them - a flag. */
		return p->lut[(uint8_t)(sy * 8 + (sin8(sx * 8 + ph) >> 2))];
	case FXC_SCROLL:
		/* Vertical bands sliding sideways. */
		return p->lut[(uint8_t)(sx * 4 - ph)];
	case FXC_CYCLE:
	case FXC_FADE:
		/* One colour for every pixel - worked out once per frame, see
		 * fxc_paint_init(). */
		return p->uniform;
	case FXC_GRADIENT:
		/* A diagonal rainbow, standing still. */
		return p->lut[(uint8_t)((sx + sy) * 4)];
	case FXC_RIPPLE: {
		/* Rings moving out from the centre - distance by
		 * max + min * 3/8 (within a few percent of the real one, no
		 * square root). */
		int dx = zoomed(p, abs(x - p->width / 2));
		int dy = p->row;
		int d = MAX(dx, dy) + (MIN(dx, dy) * 3) / 8;

		return p->lut[(uint8_t)(d * 12 - ph)];
	}
	case FXC_FIRE: {
		/* Heat: random cells of 2x2 (pattern) pixels rising with time,
		 * fading towards the top, plus a per-pixel flicker - along the
		 * palette by it, coldest first (black, red, yellow, white by
		 * default). */
		int up = p->row;
		uint32_t rise = p->t / 4;
		int cell = hash3(sx >> 1, (zoomed(p, up) + rise) >> 1, 0) & 0xff;
		int flicker = (int)(hash3(x, up, p->t) & 0x3f) - 32;
		int heat = cell * (p->height - up) / p->height + flicker + (up < 2 ? 80 : 0);

		return p->lut[CLAMP_(heat, 0, 255)];
	}
	case FXC_SPARKLE: {
		/* Every pixel twinkling on its own: fading in and out again
		 * (32 steps of the phase), its own random time to start, in a
		 * new random palette colour every time. */
		uint32_t seed = hash3(sx, sy, 1);
		uint32_t local = p->t + (seed & 0xff);
		uint32_t r = hash3(sx, sy, (local / SPARKLE_STEPS) + 2);
		unsigned int i = (((r >> 8) & 0xff) * p->n) >> 8;

		return p->lut[i * SPARKLE_STEPS + local % SPARKLE_STEPS];
	}
	case FXC_NONE:
	default:
		return p->uniform;
	}
}
