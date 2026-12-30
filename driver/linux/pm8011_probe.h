/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * What the result of the first INQUIRY of a SAS target or of IDENTIFY DEVICE of a SATA disk means for its probe. It
 * also builds in userspace, for tests/test_probe.c.
 */
#ifndef PM8011_PROBE_H
#define PM8011_PROBE_H

#ifdef __KERNEL__
#include <linux/errno.h>
#else
#include <errno.h>
#endif

#include "pm8011_proto.h"

enum pm8011_probe_result {
	PM8011_PROBE_ANSWERED,		/* the target is there, even when it has answered with an error */
	PM8011_PROBE_RETRY,		/* the target has not answered this time */
	PM8011_PROBE_STOPPED,		/* the controller is being reset or has stopped: this tells nothing of the target */
	PM8011_PROBE_FAILED,		/* another try gives the same */
};

/*
 * @error is the result of pm8011_exec_cqe(), @code the status of the completion when @error is 0, and @live whether the
 * controller works after the command.
 */
static inline enum pm8011_probe_result pm8011_classify_probe(int error, u16 code, bool live)
{
	switch (error) {
	case 0:
		break;
	case -EAGAIN:		/* the queues are closed for a reset of the controller */
	case -ECANCELED:	/* such a reset has ended the command */
	case -ENODEV:		/* the controller has stopped */
		return PM8011_PROBE_STOPPED;
	case -EBUSY:		/* no free slot */
	case -ETIMEDOUT:
		return live ? PM8011_PROBE_RETRY : PM8011_PROBE_STOPPED;
	default:
		return PM8011_PROBE_FAILED;
	}

	switch (code) {
	case PM8011_SC_OK:
	case PM8011_SC_DEVICE_ERROR:
		return PM8011_PROBE_ANSWERED;
	case PM8011_SC_BUSY:
	case PM8011_SC_TIMEOUT:
	case PM8011_SC_ABORTED:	/* also a command that has hung until pm8011_wait_command() has reset the target */
		return live ? PM8011_PROBE_RETRY : PM8011_PROBE_STOPPED;
	default:
		return PM8011_PROBE_FAILED;
	}
}

/*
 * Whether a probe with the result @ret, 0 or a negative error, says nothing of who the disk is, so that it is to be
 * asked again: the host or the controller had no place for the command, a reset has ended it, or the link is not back.
 */
static inline bool pm8011_is_transient_probe_err(int ret)
{
	switch (ret) {
	case -EAGAIN:
	case -EBUSY:
	case -ECANCELED:
	case -ENOLINK:
	case -ENOMEM:
	case -ETIMEDOUT:
		return true;
	default:
		return false;
	}
}

#endif /* PM8011_PROBE_H */
