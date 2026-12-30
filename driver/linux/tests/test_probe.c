// SPDX-License-Identifier: GPL-2.0-only
/* The userspace test of pm8011_probe.h: `make test-probe`. */
#include "../pm8011_probe.h"

#include <stdio.h>

#define ARRAY_SIZE(array) (sizeof(array) / sizeof((array)[0]))

struct probe_case {
	const char *name;
	int error;
	u16 code;
	enum pm8011_probe_result live;		/* what is expected while the controller works */
	enum pm8011_probe_result stopped;	/* and after it has stopped */
};

static const struct probe_case cases[] = {
	{ "answer", 0, PM8011_SC_OK, PM8011_PROBE_ANSWERED, PM8011_PROBE_ANSWERED },
	{ "check condition", 0, PM8011_SC_DEVICE_ERROR, PM8011_PROBE_ANSWERED, PM8011_PROBE_ANSWERED },
	{ "busy", 0, PM8011_SC_BUSY, PM8011_PROBE_RETRY, PM8011_PROBE_STOPPED },
	{ "timeout of the firmware", 0, PM8011_SC_TIMEOUT, PM8011_PROBE_RETRY, PM8011_PROBE_STOPPED },
	{ "aborted by TARGET_RESET", 0, PM8011_SC_ABORTED, PM8011_PROBE_RETRY, PM8011_PROBE_STOPPED },
	{ "link down", 0, PM8011_SC_LINK_DOWN, PM8011_PROBE_FAILED, PM8011_PROBE_FAILED },
	{ "invalid parameter", 0, PM8011_SC_INVALID_PARAM, PM8011_PROBE_FAILED, PM8011_PROBE_FAILED },
	{ "timeout of the host", -ETIMEDOUT, 0, PM8011_PROBE_RETRY, PM8011_PROBE_STOPPED },
	{ "no slot", -EBUSY, 0, PM8011_PROBE_RETRY, PM8011_PROBE_STOPPED },
	/* A reset of the controller leaves it live, and the target must not pay for it with a try. */
	{ "queues closed for a reset", -EAGAIN, 0, PM8011_PROBE_STOPPED, PM8011_PROBE_STOPPED },
	{ "ended by a reset", -ECANCELED, 0, PM8011_PROBE_STOPPED, PM8011_PROBE_STOPPED },
	{ "controller stopped", -ENODEV, 0, PM8011_PROBE_STOPPED, PM8011_PROBE_STOPPED },
	{ "no handle", -ENOLINK, 0, PM8011_PROBE_FAILED, PM8011_PROBE_FAILED },
};

int main(void)
{
	unsigned int failures = 0;
	size_t i;

	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		const struct probe_case *c = &cases[i];

		if (pm8011_classify_probe(c->error, c->code, true) != c->live) {
			fprintf(stderr, "test_probe: %s: wrong result with a live controller\n", c->name);
			failures++;
		}
		if (pm8011_classify_probe(c->error, c->code, false) != c->stopped) {
			fprintf(stderr, "test_probe: %s: wrong result with a stopped controller\n", c->name);
			failures++;
		}
	}
	if (failures) {
		fprintf(stderr, "test_probe: %u checks failed\n", failures);
		return 1;
	}
	puts("test_probe: ok");
	return 0;
}
