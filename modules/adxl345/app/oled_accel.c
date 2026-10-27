// SPDX-License-Identifier: GPL-2.0
/*
 * oled_accel - show ADXL345 acceleration on a 128x64 SSD1306 OLED
 *
 * Step 4.1: user space glues two independent drivers together:
 *
 *   leo-adxl345 (SPI1) --IIO sysfs--> oled_accel --write()--> /dev/oled-2-3c
 *
 * Every 100 ms: read in_accel_{x,y,z}_raw and in_accel_scale, compute
 * m/s^2 = raw * scale, draw a 1024-byte frame, write() it in one call.
 *
 * Panel layout (two-colour 0.96" glass):
 *   rows  0..15 (pages 0-1, yellow): title "ADXL345" + unit
 *   rows 16..63 (pages 2-7, blue):   X / Y / Z, one 16-row line each
 *
 * Usage: oled_accel [oled-node] [iio-name]
 *        defaults: /dev/oled-2-3c leo-adxl345
 */
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#define W		128
#define H		64
#define FB_SIZE		(W * H / 8)	/* 1024: must match the driver */
#define PERIOD_NS	100000000L	/* 100 ms -> 10 Hz */

static unsigned char fb[FB_SIZE];
static volatile sig_atomic_t stop;

/*
 * Classic 5x7 font, column-major, bit 0 = top row (same bit order as
 * SSD1306 pages, so a column byte drops straight into fb at scale 1).
 * Only the characters this app prints.
 */
static const struct glyph {
	char c;
	unsigned char col[5];
} font[] = {
	{ ' ', { 0x00, 0x00, 0x00, 0x00, 0x00 } },
	{ '+', { 0x08, 0x08, 0x3E, 0x08, 0x08 } },
	{ '-', { 0x08, 0x08, 0x08, 0x08, 0x08 } },
	{ '.', { 0x00, 0x60, 0x60, 0x00, 0x00 } },
	{ '/', { 0x20, 0x10, 0x08, 0x04, 0x02 } },
	{ ':', { 0x00, 0x36, 0x36, 0x00, 0x00 } },
	{ '0', { 0x3E, 0x51, 0x49, 0x45, 0x3E } },
	{ '1', { 0x00, 0x42, 0x7F, 0x40, 0x00 } },
	{ '2', { 0x42, 0x61, 0x51, 0x49, 0x46 } },
	{ '3', { 0x21, 0x41, 0x45, 0x4B, 0x31 } },
	{ '4', { 0x18, 0x14, 0x12, 0x7F, 0x10 } },
	{ '5', { 0x27, 0x45, 0x45, 0x45, 0x39 } },
	{ '6', { 0x3C, 0x4A, 0x49, 0x49, 0x30 } },
	{ '7', { 0x01, 0x71, 0x09, 0x05, 0x03 } },
	{ '8', { 0x36, 0x49, 0x49, 0x49, 0x36 } },
	{ '9', { 0x06, 0x49, 0x49, 0x29, 0x1E } },
	{ 'A', { 0x7E, 0x11, 0x11, 0x11, 0x7E } },
	{ 'D', { 0x7F, 0x41, 0x41, 0x22, 0x1C } },
	{ 'E', { 0x7F, 0x49, 0x49, 0x49, 0x41 } },
	{ 'L', { 0x7F, 0x40, 0x40, 0x40, 0x40 } },
	{ 'O', { 0x3E, 0x41, 0x41, 0x41, 0x3E } },
	{ 'R', { 0x7F, 0x09, 0x19, 0x29, 0x46 } },
	{ 'X', { 0x63, 0x14, 0x08, 0x14, 0x63 } },
	{ 'Y', { 0x07, 0x08, 0x70, 0x08, 0x07 } },
	{ 'Z', { 0x61, 0x51, 0x49, 0x45, 0x43 } },
	{ 'm', { 0x7C, 0x04, 0x18, 0x04, 0x78 } },
	{ 's', { 0x48, 0x54, 0x54, 0x54, 0x20 } },
};

static const unsigned char *glyph(char c)
{
	size_t i;

	for (i = 0; i < sizeof(font) / sizeof(font[0]); i++)
		if (font[i].c == c)
			return font[i].col;
	return font[0].col;	/* unknown -> blank */
}

/* SSD1306 page format: byte fb[page * 128 + x], bit (y % 8) */
static void set_pixel(int x, int y)
{
	if (x < 0 || x >= W || y < 0 || y >= H)
		return;
	fb[(y / 8) * W + x] |= 1u << (y % 8);
}

/* Draw one character with its top-left corner at (x, y), scaled 1x/2x */
static void draw_char(int x, int y, char c, int scale)
{
	const unsigned char *col = glyph(c);
	int cx, cy, sx, sy;

	for (cx = 0; cx < 5; cx++)
		for (cy = 0; cy < 7; cy++)
			if (col[cx] & (1u << cy))
				for (sx = 0; sx < scale; sx++)
					for (sy = 0; sy < scale; sy++)
						set_pixel(x + cx * scale + sx,
							  y + cy * scale + sy);
}

/* 6 * scale pixels per character: 5 columns + 1 column gap */
static void draw_str(int x, int y, const char *s, int scale)
{
	for (; *s; s++, x += 6 * scale)
		draw_char(x, y, *s, scale);
}

/* Find /sys/bus/iio/devices/iio:deviceN whose name matches */
static int find_iio(const char *name, char *dir, size_t len)
{
	const char *base = "/sys/bus/iio/devices";
	struct dirent *de;
	char path[512], buf[64];
	DIR *d = opendir(base);
	int found = 0;

	if (!d)
		return -errno;
	while (!found && (de = readdir(d))) {
		FILE *f;

		if (strncmp(de->d_name, "iio:device", 10))
			continue;
		snprintf(path, sizeof(path), "%s/%s/name", base, de->d_name);
		f = fopen(path, "r");
		if (!f)
			continue;
		if (fgets(buf, sizeof(buf), f)) {
			buf[strcspn(buf, "\n")] = '\0';
			if (!strcmp(buf, name)) {
				snprintf(dir, len, "%s/%s", base, de->d_name);
				found = 1;
			}
		}
		fclose(f);
	}
	closedir(d);
	return found ? 0 : -ENODEV;
}

static int open_attr(const char *dir, const char *attr)
{
	char path[512];
	int fd;

	snprintf(path, sizeof(path), "%s/%s", dir, attr);
	fd = open(path, O_RDONLY);
	if (fd < 0)
		perror(path);
	return fd;
}

/*
 * Keep the sysfs fd open and pread() at offset 0 each time: every read
 * from offset 0 calls the driver's show() again (here read_raw()), so we
 * get a fresh value without paying open()/close() 40 times a second.
 */
static int read_attr(int fd, double *val)
{
	char buf[32];
	ssize_t n = pread(fd, buf, sizeof(buf) - 1, 0);

	if (n <= 0)
		return n < 0 ? -errno : -EIO;
	buf[n] = '\0';
	*val = strtod(buf, NULL);
	return 0;
}

static void on_signal(int sig)
{
	(void)sig;
	stop = 1;
}

/* One frame per write(): the driver rejects anything but FB_SIZE bytes */
static int show(int oled)
{
	ssize_t n = write(oled, fb, sizeof(fb));

	if (n != (ssize_t)sizeof(fb)) {
		perror("write oled");
		return -1;
	}
	return 0;
}

int main(int argc, char **argv)
{
	const char *oled_path = argc > 1 ? argv[1] : "/dev/oled-2-3c";
	const char *iio_name = argc > 2 ? argv[2] : "leo-adxl345";
	static const char axis[3] = { 'X', 'Y', 'Z' };
	static const char *raw_attr[3] = {
		"in_accel_x_raw", "in_accel_y_raw", "in_accel_z_raw",
	};
	int fd_raw[3], fd_scale, oled, i, ret = 1;
	struct timespec next;
	struct sigaction sa;
	char dir[300];

	oled = open(oled_path, O_WRONLY);
	if (oled < 0) {
		perror(oled_path);
		return 1;
	}

	if (find_iio(iio_name, dir, sizeof(dir))) {
		fprintf(stderr, "no IIO device named %s (driver loaded?)\n",
			iio_name);
		goto out_oled;
	}
	printf("%s -> %s\n", dir, oled_path);

	for (i = 0; i < 3; i++) {
		fd_raw[i] = open_attr(dir, raw_attr[i]);
		if (fd_raw[i] < 0)
			goto out_oled;
	}
	fd_scale = open_attr(dir, "in_accel_scale");
	if (fd_scale < 0)
		goto out_oled;

	/* Ctrl-C: leave the loop, blank the panel, exit cleanly */
	memset(&sa, 0, sizeof(sa));
	sa.sa_handler = on_signal;
	sigaction(SIGINT, &sa, NULL);
	sigaction(SIGTERM, &sa, NULL);

	/*
	 * Absolute deadlines: next += 100 ms. A relative usleep(100 ms) would
	 * add the loop's own run time (~25 ms of I2C) to every period.
	 */
	clock_gettime(CLOCK_MONOTONIC, &next);

	while (!stop) {
		double raw, scale;
		char line[16];
		int err = 0;

		memset(fb, 0, sizeof(fb));
		draw_str(0, 1, "ADXL345", 2);	/* yellow band, 14 rows tall */
		draw_str(98, 8, "m/s2", 1);

		/*
		 * Scale is re-read every frame: if someone changes the range
		 * (write_raw, step 3.5) raw values change but m/s^2 must not.
		 */
		if (read_attr(fd_scale, &scale))
			err = 1;

		for (i = 0; i < 3 && !err; i++) {
			if (read_attr(fd_raw[i], &raw)) {
				err = 1;
				break;
			}
			/* "X: +9.81": 8 chars * 12 px = 96 px wide, 14 rows */
			snprintf(line, sizeof(line), "%c:%+6.2f", axis[i],
				 raw * scale);
			draw_str(0, 17 + i * 16, line, 2);
		}
		if (err)
			draw_str(0, 33, "ERROR", 2);

		if (show(oled))
			break;

		next.tv_nsec += PERIOD_NS;
		if (next.tv_nsec >= 1000000000L) {
			next.tv_nsec -= 1000000000L;
			next.tv_sec++;
		}
		/* EINTR on Ctrl-C: the loop condition picks up 'stop' */
		clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
	}

	/* Blank the panel so a stale reading is not left on screen */
	memset(fb, 0, sizeof(fb));
	show(oled);
	ret = 0;
out_oled:
	close(oled);
	return ret;
}
