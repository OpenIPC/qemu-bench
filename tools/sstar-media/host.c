#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static long sh(int op, void *arg)
{
	register long r0 asm("r0") = op;
	register void *r1 asm("r1") = arg;

	asm volatile(".arm\n\tsvc #0x123456" : "+r"(r0) : "r"(r1) : "memory", "cc");
	return r0;
}

static int put(int fd, const char *name)
{
	static char buf[65536];
	static char path[256];
	long a[3];
	long h, n;

	snprintf(path, sizeof(path), "%s", name);
	a[0] = (long)path;
	a[1] = 5;
	a[2] = strlen(path);
	h = sh(1, a);
	if (h < 0)
		return 1;
	while ((n = read(fd, buf, sizeof(buf))) > 0) {
		a[0] = h;
		a[1] = (long)buf;
		a[2] = n;
		if (sh(5, a))
			return 1;
	}
	a[0] = h;
	sh(2, a);
	return n < 0;
}

int main(int argc, char **argv)
{
	if (argc >= 3 && !strcmp(argv[1], "put")) {
		int fd = strcmp(argv[2], "-") ? open(argv[2], O_RDONLY) : 0;
		const char *b = strrchr(argv[2], '/');

		if (fd < 0) {
			perror(argv[2]);
			return 1;
		}
		return put(fd, argc > 3 ? argv[3] : b ? b + 1 : argv[2]);
	}
	if (argc == 2 && !strcmp(argv[1], "exit"))
		return sh(0x18, (void *)0x20026);
	fprintf(stderr, "host put <file|-> [name] | host exit\n");
	return 2;
}
