/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _SHIBA_BOOTLOADER_SELECTOR_CORE_H
#define _SHIBA_BOOTLOADER_SELECTOR_CORE_H

#ifdef __KERNEL__
#include <linux/errno.h>
#include <linux/types.h>
#else
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#endif

#define SHIBA_SELECTOR_BOOTLOADER 0xfcU

enum shiba_selector_command {
	SHIBA_SELECTOR_ARM,
	SHIBA_SELECTOR_CLEAR,
};

struct shiba_selector_io {
	int (*read)(void *context, unsigned int *value);
	int (*write)(void *context, unsigned int value);
	void *context;
};

struct shiba_selector_state {
	bool arm_attempted;
	bool may_have_written;
	bool clear_attempted;
	bool sealed;
	unsigned int last_value;
	bool last_read_valid;
	int last_error;
};

/* Caller serializes access; state is initialized once per boot. */
static inline int shiba_selector_error(struct shiba_selector_state *state,
				       int error)
{
	state->last_error = error > 0 ? -EIO : error;
	return state->last_error;
}

static inline int shiba_selector_read(struct shiba_selector_state *state,
				     const struct shiba_selector_io *io,
				     unsigned int *value)
{
	unsigned int observed = 0;
	int error;

	if (!state)
		return -EINVAL;
	if (state->sealed)
		return shiba_selector_error(state, -ESHUTDOWN);
	if (!io || !io->read || !value)
		return shiba_selector_error(state, -EINVAL);
	state->last_read_valid = false;
	error = io->read(io->context, &observed);
	if (error)
		return shiba_selector_error(state, error);
	state->last_value = observed;
	state->last_read_valid = true;
	*value = observed;
	return shiba_selector_error(state, 0);
}

static inline int shiba_selector_run(struct shiba_selector_state *state,
				    const struct shiba_selector_io *io,
				    enum shiba_selector_command command)
{
	unsigned int value, target;
	int error, read_error;

	if (!state)
		return -EINVAL;
	if (state->sealed)
		return shiba_selector_error(state, -ESHUTDOWN);
	if (!io || !io->read || !io->write)
		return shiba_selector_error(state, -EINVAL);
	switch (command) {
	case SHIBA_SELECTOR_ARM:
		if (state->arm_attempted)
			return shiba_selector_error(state, -EALREADY);
		state->arm_attempted = true;
		target = SHIBA_SELECTOR_BOOTLOADER;
		break;
	case SHIBA_SELECTOR_CLEAR:
		if (!state->may_have_written)
			return shiba_selector_error(state, -EPERM);
		if (state->clear_attempted)
			return shiba_selector_error(state, -EALREADY);
		state->clear_attempted = true;
		target = 0;
		break;
	default:
		return shiba_selector_error(state, -EINVAL);
	}
	error = shiba_selector_read(state, io, &value);
	if (error)
		return error;
	if (command == SHIBA_SELECTOR_CLEAR && value == 0)
		return 0;
	if (value != (command == SHIBA_SELECTOR_ARM ? 0 : SHIBA_SELECTOR_BOOTLOADER))
		return shiba_selector_error(state, -EBUSY);
	state->may_have_written = true;
	error = io->write(io->context, target);
	read_error = shiba_selector_read(state, io, &value);
	if (error)
		return shiba_selector_error(state, error);
	if (read_error)
		return read_error;
	if (value != target)
		return shiba_selector_error(state, -EIO);
	return shiba_selector_error(state, 0);
}

static inline int shiba_selector_parse(const char *text, size_t length,
				      enum shiba_selector_command *command)
{
	if (!text || !command || length < 3 || length > 6)
		return -EINVAL;
	if (text[length - 1] == '\n')
		length--;
	if (length == 3 && text[0] == 'a' && text[1] == 'r' && text[2] == 'm') {
		*command = SHIBA_SELECTOR_ARM;
		return 0;
	}
	if (length == 5 && text[0] == 'c' && text[1] == 'l' &&
	    text[2] == 'e' && text[3] == 'a' && text[4] == 'r') {
		*command = SHIBA_SELECTOR_CLEAR;
		return 0;
	}
	return -EINVAL;
}

static inline void shiba_selector_seal(struct shiba_selector_state *state)
{
	if (state)
		state->sealed = true;
}

#define SHIBA_SELECTOR_CMDLINE_MAX 16384U

static inline bool shiba_selector_space(char c)
{
	return c == ' ' || c == '\t' || c == '\n' || c == '\r' ||
	       c == '\f' || c == '\v';
}

static inline bool shiba_selector_token_equal(const char *token, size_t length,
					      const char *expected, size_t count,
					      bool skip_quotes)
{
	size_t i, matched = 0;

	for (i = 0; i < length; i++) {
		if (skip_quotes && token[i] == '"')
			continue;
		if (matched == count || token[i] != expected[matched])
			return false;
		matched++;
	}
	return matched == count;
}

/* Alias and quoted prefixes can only refuse, never enable the experiment. */
static inline bool shiba_selector_name_prefix(const char *token, size_t length)
{
	static const char name[] = "shiba_selector_test";
	size_t i, matched = 0;
	char c;

	for (i = 0; i < length; i++) {
		c = token[i];
		if (c == '"')
			continue;
		if (c == '-')
			c = '_';
		if (c != name[matched])
			return false;
		if (++matched == sizeof(name) - 1)
			return true;
	}
	return false;
}

/*
 * Length includes the sole terminal NUL; no byte outside that span is read.
 * Linux saved_command_line_len excludes NUL, so the caller adds one.
 * Quotes group tokens but cannot turn a quoted opt-in into a literal opt-in.
 * A raw standalone -- ends the option region; its init arguments are ignored.
 */
static inline bool shiba_selector_cmdline_allowed(const char *raw, size_t length)
{
	static const char optin[] = "shiba_selector_test=1";
	size_t i, start, count;
	bool found = false, quoted;

	if (!raw || !length || length > SHIBA_SELECTOR_CMDLINE_MAX)
		return false;
	if (raw[length - 1] != '\0')
		return false;
	for (i = 0; i < length - 1; i++)
		if (raw[i] == '\0')
			return false;
	for (i = 0; i < length - 1;) {
		if (shiba_selector_space(raw[i])) {
			i++;
			continue;
		}
		start = i;
		quoted = false;
		for (; i < length - 1; i++) {
			if (!quoted && shiba_selector_space(raw[i]))
				break;
			if (raw[i] == '"')
				quoted = !quoted;
		}
		if (quoted)
			return false;
		count = i - start;
		if (shiba_selector_token_equal(raw + start, count, "--", 2, false))
			return found;
		/* Linux also recognizes outer-quoted --; refuse that ambiguity. */
		if (shiba_selector_token_equal(raw + start, count, "--", 2, true))
			return false;
		if (shiba_selector_name_prefix(raw + start, count)) {
			if (found || !shiba_selector_token_equal(raw + start, count,
					optin, sizeof(optin) - 1, false))
				return false;
			found = true;
		}
	}
	return found;
}

#endif
