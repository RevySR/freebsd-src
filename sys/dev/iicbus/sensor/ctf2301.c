/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

#include "opt_fdt_thermal.h"

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/module.h>
#include <sys/sx.h>
#include <sys/sysctl.h>
#include <machine/bus.h>

#ifdef DEV_FDT_THERMAL
#include <sys/taskqueue.h>
#include <dev/fdt/fdt_thermal.h>
#endif
#include <dev/ofw/openfirm.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/iicbus/iicbus.h>
#include <dev/iicbus/iiconf.h>

#define	LOCAL_HI	0x00
#define	LOCAL_LO	0x15
#define	REMOTE_HI	0x01
#define	REMOTE_LO	0x10
#define	REMOTE_U_HI	0x31
#define	REMOTE_U_LO	0x32
#define	ALERT_STATUS	0x02
#define	 ALERT_LOCAL_HI	(1U << 6)
#define	 ALERT_REMOTE_HI	(1U << 4)
#define	 ALERT_REMOTE_LO	(1U << 3)
#define	 ALERT_FAULT	(1U << 2)
#define	 ALERT_CRIT	(1U << 1)
#define	 ALERT_TACH	(1U << 0)
#define	CONFIG		0x03
#define	 CONFIG_STANDBY	(1U << 6)
#define	 CONFIG_TACH	(1U << 2)
#define	 CONFIG_CRIT_RW	(1U << 1)
#define	CONV_RATE	0x04
#define	LOCAL_MAX_HI	0x05
#define	LOCAL_MAX_LO	0x06
#define	REMOTE_MAX_HI	0x07
#define	REMOTE_MAX_LO	0x13
#define	REMOTE_MIN_HI	0x08
#define	REMOTE_MIN_LO	0x14
#define	REMOTE_OFF_HI	0x11
#define	REMOTE_OFF_LO	0x12
#define	REMOTE_CRIT	0x19
#define	CRIT_HYST	0x21
#define	 HYST_MASK	0x7f
#define	ENHANCED	0x45
#define	 LUT_HIGH_RES	(1U << 5)
#define	 PWM_HIGH_RES	(1U << 4)
#define	 UNSIGNED_HIGH	(1U << 3)
#define	TACH_LO		0x46
#define	TACH_HI		0x47
#define	TACH_LIMIT_LO	0x48
#define	TACH_LIMIT_HI	0x49
#define	FAN_CONFIG	0x4a
#define	 PWM_MANUAL	(1U << 5)
#define	 PWM_SLOW	(1U << 3)
#define	PWM_VALUE	0x4c
#define	PWM_FREQ	0x4d
#define	 PWM_DIV_MASK	0x1f
#define	LUT_OFFSET	0x4e
#define	 LUT_OFFSET_MASK	0x3f
#define	LUT_HYST	0x4f
#define	 LUT_HYST_MASK	0x1f
#define	LUT_POINTS	12
#define	LUT_TEMP(i)	(0x50 + 2 * (i))
#define	LUT_PWM(i)	(0x51 + 2 * (i))

#define	PWM_MODE_MANUAL	1
#define	PWM_MODE_AUTO	2
#define	CTF_ZERO_MK	273150	/* Zero degrees Celsius in millikelvin. */
#define	CTF_DEGREE	256	/* Temperature register units per degree. */
#define	LOCAL_STEP	(CTF_DEGREE / 16)
#define	REMOTE_STEP	(CTF_DEGREE / 8)

/* A two-pulse fan is measured over one revolution at 90 kHz. */
#define	TACH_PER_MIN	(90000 * 60)
#define	TACH_MASK	0xfffc	/* Bits 1:0 select the edges to count. */

/* PWM period is twice the divisor in cycles of the selected clock. */
#define	PWM_FAST_HZ	360000
#define	PWM_SLOW_HZ	1400
#define	PWM_HIGH_RES_HZ	22500

struct ctf_pwm {
	uint8_t config;
	uint8_t enhanced;
	uint8_t divisor;
};

struct ctf_softc {
	struct sx lock;
	struct sysctl_ctx_list sysctls;
	uint8_t config_changes;
	bool managed;
#ifdef DEV_FDT_THERMAL
	struct fdt_thermal cooler;
	struct timeout_task poll;
	int state;
	u_int errors;
	bool saved_auto;
	uint8_t saved_duty;
#endif
};

static int
ctf_read_byte(device_t dev, uint8_t reg, uint8_t *value)
{

	return (iic2errno(iicdev_readfrom(dev, reg, value, 1, IIC_WAIT)));
}

static int
ctf_write_byte(device_t dev, uint8_t reg, uint8_t value)
{

	return (iic2errno(iicdev_writeto(dev, reg, &value, 1, IIC_WAIT)));
}

static int
ctf_write_pair(device_t dev, uint8_t first, uint8_t second, uint8_t a,
    uint8_t b)
{
	uint8_t old;
	int error;

	error = ctf_read_byte(dev, first, &old);
	if (error != 0)
		return (error);
	error = ctf_write_byte(dev, first, a);
	if (error != 0)
		return (error);
	error = ctf_write_byte(dev, second, b);
	if (error != 0 && ctf_write_byte(dev, first, old) != 0)
		device_printf(dev, "Cannot restore register %#x\n", first);
	return (error);
}

static int
ctf_read(device_t dev, uint8_t hi, uint8_t lo, uint16_t *value)
{
	uint8_t h, l;
	int error;

	error = ctf_read_byte(dev, hi, &h);
	if (error == 0)
		error = ctf_read_byte(dev, lo, &l);
	if (error != 0)
		return (error);
	*value = ((uint16_t)h << 8) | l;
	return (0);
}

static int
ctf_fan(SYSCTL_HANDLER_ARGS)
{
	device_t dev = arg1;
	struct ctf_softc *sc = device_get_softc(dev);
	uint8_t lo, hi;
	uint16_t count;
	int error, rpm;

	/* The low byte latches the high byte of the tachometer count. */
	sx_xlock(&sc->lock);
	error = ctf_read_byte(dev, arg2, &lo);
	if (error == 0)
		error = ctf_read_byte(dev, arg2 == TACH_LO ? TACH_HI :
		    TACH_LIMIT_HI, &hi);
	sx_xunlock(&sc->lock);
	if (error != 0)
		return (error);
	count = ((hi << 8) | lo) & TACH_MASK;
	rpm = count == 0 || count == TACH_MASK ? 0 : TACH_PER_MIN / count;
	error = sysctl_handle_int(oidp, &rpm, 0, req);
	if (error != 0 || req->newptr == NULL)
		return (error);
	if (arg2 != TACH_LIMIT_LO)
		return (EPERM);
	if (rpm < 0)
		return (EINVAL);
	count = rpm == 0 ? TACH_MASK :
	    MIN(TACH_PER_MIN / rpm, TACH_MASK) & TACH_MASK;
	if (count == 0)
		return (ERANGE);

	sx_xlock(&sc->lock);
	error = ctf_write_pair(dev, TACH_LIMIT_LO, TACH_LIMIT_HI,
	    count & 0xff, count >> 8);
	sx_xunlock(&sc->lock);
	return (error);
}

static int
ctf_pwm_config(device_t dev, struct ctf_pwm *pwm)
{
	int error;

	error = ctf_read_byte(dev, FAN_CONFIG, &pwm->config);
	if (error == 0)
		error = ctf_read_byte(dev, ENHANCED, &pwm->enhanced);
	if (error == 0)
		error = ctf_read_byte(dev, PWM_FREQ, &pwm->divisor);
	return (error);
}

static int
ctf_pwm_period(const struct ctf_pwm *pwm)
{
	int div;

	div = pwm->divisor & PWM_DIV_MASK;
	return (2 * MAX(div, 1));
}

static int
ctf_pwm_clock(const struct ctf_pwm *pwm)
{

	return ((pwm->config & PWM_SLOW) != 0 ? PWM_SLOW_HZ : PWM_FAST_HZ);
}

static int
ctf_pwm_frequency(const struct ctf_pwm *pwm)
{

	return (ctf_pwm_clock(pwm) / ctf_pwm_period(pwm));
}

static int
ctf_pwm_scale(const struct ctf_pwm *pwm)
{

	if ((pwm->enhanced & PWM_HIGH_RES) != 0 &&
	    ctf_pwm_frequency(pwm) == PWM_HIGH_RES_HZ)
		return (UINT8_MAX);
	return (ctf_pwm_period(pwm));
}

static struct ctf_pwm
ctf_pwm_select(const struct ctf_pwm *old, int hz)
{
	static const uint8_t clocks[] = { 0, PWM_SLOW };
	struct ctf_pwm next, candidate;
	int64_t best, diff;
	int div, i, period;

	best = INT64_MAX;
	candidate = next = *old;
	for (i = 0; i < nitems(clocks); i++) {
		candidate.config = (old->config & ~PWM_SLOW) | clocks[i];
		for (div = 1; div <= PWM_DIV_MASK; div++) {
			candidate.divisor = div;
			/* Compare errors before rounding to whole hertz. */
			period = ctf_pwm_period(&candidate);
			diff = (int64_t)hz * period - ctf_pwm_clock(&candidate);
			if (diff < 0)
				diff = -diff;
			if (best == INT64_MAX ||
			    diff * ctf_pwm_period(&next) < best * period) {
				best = diff;
				next = candidate;
			}
		}
	}
	if (ctf_pwm_frequency(&next) == PWM_HIGH_RES_HZ)
		next.enhanced |= PWM_HIGH_RES;
	else
		next.enhanced &= ~PWM_HIGH_RES;
	return (next);
}

static int
ctf_pwm_set_frequency(device_t dev, const struct ctf_pwm *old, int hz)
{
	struct change {
		uint8_t reg;
		uint8_t old;
		uint8_t value;
	};
	/* Clock, divisor, resolution, current duty and the twelve LUT duties. */
	struct change changes[4 + LUT_POINTS];
	struct ctf_pwm next;
	int error, i, n, scale, newscale;
	uint8_t raw, reg;

	if (hz <= 0)
		return (EINVAL);
	if ((old->config & PWM_MANUAL) == 0)
		return (EPERM);
	next = ctf_pwm_select(old, hz);

	n = 0;
	changes[n++] = (struct change){ PWM_FREQ, old->divisor, next.divisor };
	changes[n++] = (struct change){ FAN_CONFIG, old->config, next.config };
	changes[n++] = (struct change){ ENHANCED, old->enhanced, next.enhanced };

	/* Duty counts depend on the period, including the stored curve. */
	scale = ctf_pwm_scale(old);
	newscale = ctf_pwm_scale(&next);
	if (newscale != scale) {
		for (i = 0; i <= LUT_POINTS; i++) {
			reg = i == 0 ? PWM_VALUE : LUT_PWM(i - 1);
			error = ctf_read_byte(dev, reg, &raw);
			if (error != 0)
				return (error);
			changes[n++] = (struct change){ reg, raw,
			    (MIN(raw, scale) * newscale + scale / 2) / scale };
		}
	}

	for (i = 0; i < n; i++) {
		if (changes[i].value == changes[i].old)
			continue;
		error = ctf_write_byte(dev, changes[i].reg, changes[i].value);
		if (error != 0)
			goto restore;
	}
	return (0);

restore:
	while (--i >= 0) {
		if (changes[i].value != changes[i].old &&
		    ctf_write_byte(dev, changes[i].reg, changes[i].old) != 0)
			device_printf(dev, "Cannot restore register %#x\n",
			    changes[i].reg);
	}
	return (error);
}

static int
ctf_write_pwm(device_t dev, uint8_t reg, int scale, int value)
{
	uint8_t raw;

	if (value < 0 || value > UINT8_MAX)
		return (EINVAL);
	raw = (value * scale + UINT8_MAX / 2) / UINT8_MAX;
	return (ctf_write_byte(dev, reg, raw));
}

static int
ctf_pwm(SYSCTL_HANDLER_ARGS)
{
	device_t dev = arg1;
	struct ctf_softc *sc = device_get_softc(dev);
	struct ctf_pwm pwm;
	uint8_t raw;
	int error, scale, value;

	sx_xlock(&sc->lock);
	if (req->newptr != NULL && sc->managed) {
		error = EBUSY;
		goto out;
	}
	error = ctf_pwm_config(dev, &pwm);
	if (error != 0)
		goto out;
	if (arg2 == PWM_FREQ) {
		value = ctf_pwm_frequency(&pwm);
		error = sysctl_handle_int(oidp, &value, 0, req);
		if (error == 0 && req->newptr != NULL)
			error = ctf_pwm_set_frequency(dev, &pwm, value);
		goto out;
	}
	error = ctf_read_byte(dev, arg2, &raw);
	if (error != 0)
		goto out;
	scale = ctf_pwm_scale(&pwm);
	value = (MIN(raw, scale) * UINT8_MAX + scale / 2) / scale;
	error = sysctl_handle_int(oidp, &value, 0, req);
	if (error != 0 || req->newptr == NULL)
		goto out;
	if ((pwm.config & PWM_MANUAL) == 0)
		error = EPERM;
	else
		error = ctf_write_pwm(dev, arg2, scale, value);
out:
	sx_xunlock(&sc->lock);
	return (error);
}

static int
ctf_check_curve(device_t dev)
{
	uint8_t last_pwm, last_temp, pwm, temp;
	int error, i;

	last_temp = last_pwm = 0;
	for (i = 0; i < LUT_POINTS; i++) {
		error = ctf_read_byte(dev, LUT_TEMP(i), &temp);
		if (error == 0)
			error = ctf_read_byte(dev, LUT_PWM(i), &pwm);
		if (error != 0)
			return (error);
		if (temp < last_temp || pwm < last_pwm)
			return (EINVAL);
		last_temp = temp;
		last_pwm = pwm;
	}
	return (0);
}

static int
ctf_pwm_mode(SYSCTL_HANDLER_ARGS)
{
	device_t dev = arg1;
	struct ctf_softc *sc = device_get_softc(dev);
	uint8_t config;
	int error, mode;

	sx_xlock(&sc->lock);
	if (req->newptr != NULL && sc->managed) {
		error = EBUSY;
		goto out;
	}
	error = ctf_read_byte(dev, FAN_CONFIG, &config);
	if (error != 0)
		goto out;
	mode = (config & PWM_MANUAL) != 0 ? PWM_MODE_MANUAL : PWM_MODE_AUTO;
	error = sysctl_handle_int(oidp, &mode, 0, req);
	if (error != 0 || req->newptr == NULL)
		goto out;
	switch (mode) {
	case PWM_MODE_AUTO:
		error = ctf_check_curve(dev);
		if (error != 0)
			goto out;
		config &= ~PWM_MANUAL;
		break;
	case PWM_MODE_MANUAL:
		config |= PWM_MANUAL;
		break;
	default:
		error = EINVAL;
		goto out;
	}
	error = ctf_write_byte(dev, FAN_CONFIG, config);
out:
	sx_xunlock(&sc->lock);
	return (error);
}

static int
ctf_curve_temp(SYSCTL_HANDLER_ARGS)
{
	device_t dev = arg1;
	struct ctf_softc *sc = device_get_softc(dev);
	uint8_t config, enhanced, offset, raw;
	int base, error, step, temp;

	sx_xlock(&sc->lock);
	if (req->newptr != NULL && sc->managed) {
		error = EBUSY;
		goto out;
	}
	error = ctf_read_byte(dev, ENHANCED, &enhanced);
	if (error == 0)
		error = ctf_read_byte(dev, LUT_OFFSET, &offset);
	if (error == 0)
		error = ctf_read_byte(dev, arg2, &raw);
	if (error != 0)
		goto out;
	base = CTF_ZERO_MK + (offset & LUT_OFFSET_MASK) * 1000;
	step = (enhanced & LUT_HIGH_RES) != 0 ? 500 : 1000;
	temp = base + raw * step;
	error = sysctl_handle_int(oidp, &temp, 0, req);
	if (error != 0 || req->newptr == NULL)
		goto out;
	if (temp < base) {
		error = ERANGE;
		goto out;
	}
	temp = (temp - base + step / 2) / step;
	if (temp > ((enhanced & LUT_HIGH_RES) != 0 ? UINT8_MAX : INT8_MAX)) {
		error = ERANGE;
		goto out;
	}
	error = ctf_read_byte(dev, FAN_CONFIG, &config);
	if (error == 0) {
		if ((config & PWM_MANUAL) == 0)
			error = EPERM;
		else
			error = ctf_write_byte(dev, arg2, temp);
	}
out:
	sx_xunlock(&sc->lock);
	return (error);
}

static int
ctf_curve_hyst(SYSCTL_HANDLER_ARGS)
{
	device_t dev = arg1;
	struct ctf_softc *sc = device_get_softc(dev);
	uint8_t raw;
	int error, value;

	sx_xlock(&sc->lock);
	if (req->newptr != NULL && sc->managed) {
		error = EBUSY;
		goto out;
	}
	error = ctf_read_byte(dev, LUT_HYST, &raw);
	if (error != 0)
		goto out;
	value = raw & LUT_HYST_MASK;
	error = sysctl_handle_int(oidp, &value, 0, req);
	if (error != 0 || req->newptr == NULL)
		goto out;
	if (value < 0 || value > LUT_HYST_MASK)
		error = ERANGE;
	else
		error = ctf_write_byte(dev, LUT_HYST, value);
out:
	sx_xunlock(&sc->lock);
	return (error);
}

static void
ctf_add_curve(device_t dev, struct sysctl_ctx_list *ctx,
    struct sysctl_oid_list *tree)
{
	struct sysctl_oid *curve, *point;
	char name[16];
	int i;

	SYSCTL_ADD_PROC(ctx, tree, OID_AUTO, "pwm_mode",
	    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_MPSAFE, dev, 0,
	    ctf_pwm_mode, "I", "Fan control (1 manual, 2 automatic)");
	curve = SYSCTL_ADD_NODE(ctx, tree, OID_AUTO, "curve",
	    CTLFLAG_RD | CTLFLAG_MPSAFE | CTLFLAG_SKIP, NULL,
	    "Automatic fan control");
	SYSCTL_ADD_PROC(ctx, SYSCTL_CHILDREN(curve), OID_AUTO, "hysteresis",
	    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_MPSAFE, dev, 0,
	    ctf_curve_hyst, "I", "Hysteresis in degrees Celsius for all points");
	for (i = 0; i < LUT_POINTS; i++) {
		snprintf(name, sizeof(name), "point%d", i + 1);
		point = SYSCTL_ADD_NODE(ctx, SYSCTL_CHILDREN(curve), OID_AUTO,
		    name, CTLFLAG_RD | CTLFLAG_MPSAFE, NULL, "Fan curve point");
		SYSCTL_ADD_PROC(ctx, SYSCTL_CHILDREN(point), OID_AUTO, "temp",
		    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_MPSAFE, dev, LUT_TEMP(i),
		    ctf_curve_temp, "IK3", "Remote temperature threshold");
		SYSCTL_ADD_PROC(ctx, SYSCTL_CHILDREN(point), OID_AUTO, "pwm",
		    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_MPSAFE, dev, LUT_PWM(i),
		    ctf_pwm, "I", "Fan duty cycle (0 to 255)");
	}
}

static int
ctf_millicelsius(int raw)
{
	int bias;

	bias = raw < 0 ? -CTF_DEGREE / 2 : CTF_DEGREE / 2;
	return ((raw * 1000 + bias) / CTF_DEGREE);
}

static int
ctf_temperature(SYSCTL_HANDLER_ARGS)
{
	device_t dev = arg1;
	struct ctf_softc *sc = device_get_softc(dev);
	uint16_t v;
	int error, raw, temp;

	sx_xlock(&sc->lock);
	if (arg2 == LOCAL_HI) {
		error = ctf_read(dev, LOCAL_HI, LOCAL_LO, &v);
		if (error == 0)
			raw = (int16_t)rounddown2(v, LOCAL_STEP);
	} else {
		error = ctf_read(dev, REMOTE_U_HI, REMOTE_U_LO, &v);
		if (error == 0) {
			/* Negative temperatures need the signed register. */
			if (v == 0) {
				error = ctf_read(dev, REMOTE_HI, REMOTE_LO, &v);
				raw = (int16_t)rounddown2(v, REMOTE_STEP);
			} else
				raw = rounddown2(v, REMOTE_STEP);
		}
	}
	sx_xunlock(&sc->lock);
	if (error != 0)
		return (error);
	/* IK3 takes thousandths of a kelvin. */
	temp = CTF_ZERO_MK + ctf_millicelsius(raw);
	return (sysctl_handle_int(oidp, &temp, 0, req));
}

static int
ctf_limit(SYSCTL_HANDLER_ARGS)
{
	device_t dev = arg1;
	struct ctf_softc *sc = device_get_softc(dev);
	int64_t mc;
	int base, error, raw, step, value;
	uint16_t v;
	uint8_t enhanced, lo;
	bool unsigned_format;

	base = CTF_ZERO_MK;
	step = REMOTE_STEP;
	unsigned_format = false;
	sx_xlock(&sc->lock);
	switch (arg2) {
	case LOCAL_MAX_HI:
		lo = LOCAL_MAX_LO;
		step = LOCAL_STEP;
		break;
	case REMOTE_MIN_HI:
		lo = REMOTE_MIN_LO;
		break;
	case REMOTE_MAX_HI:
		lo = REMOTE_MAX_LO;
		error = ctf_read_byte(dev, ENHANCED, &enhanced);
		if (error != 0)
			goto out;
		unsigned_format = (enhanced & UNSIGNED_HIGH) != 0;
		break;
	case REMOTE_OFF_HI:
		lo = REMOTE_OFF_LO;
		base = 0;	/* A relative offset in millidegrees Celsius. */
		break;
	default:
		error = EINVAL;
		goto out;
	}
	error = ctf_read(dev, arg2, lo, &v);
	if (error != 0)
		goto out;
	v = rounddown2(v, step);
	value = base + ctf_millicelsius(unsigned_format ? v : (int16_t)v);
	error = sysctl_handle_int(oidp, &value, 0, req);
	if (error != 0 || req->newptr == NULL)
		goto out;

	mc = (int64_t)value - base;
	raw = (mc * (CTF_DEGREE / step) + (mc < 0 ? -500 : 500)) / 1000;
	if (raw < (unsigned_format ? 0 : INT16_MIN / step) ||
	    raw > (unsigned_format ? UINT16_MAX : INT16_MAX) / step) {
		error = ERANGE;
		goto out;
	}
	v = raw * step;
	error = ctf_write_pair(dev, arg2, lo, v >> 8, v & 0xff);
out:
	sx_xunlock(&sc->lock);
	return (error);
}

static int
ctf_critical(SYSCTL_HANDLER_ARGS)
{
	device_t dev = arg1;
	struct ctf_softc *sc = device_get_softc(dev);
	uint8_t config, enhanced, raw;
	int64_t mc;
	int critical, error, value;
	bool unsigned_format;

	sx_xlock(&sc->lock);
	error = ctf_read_byte(dev, ENHANCED, &enhanced);
	if (error == 0)
		error = ctf_read_byte(dev, REMOTE_CRIT, &raw);
	if (error != 0)
		goto out;
	unsigned_format = (enhanced & UNSIGNED_HIGH) != 0;
	critical = unsigned_format ? raw : (int8_t)raw;
	value = CTF_ZERO_MK + critical * 1000;
	if (arg2 == CRIT_HYST) {
		error = ctf_read_byte(dev, CRIT_HYST, &raw);
		if (error != 0)
			goto out;
		value -= (raw & HYST_MASK) * 1000;
	}
	error = sysctl_handle_int(oidp, &value, 0, req);
	if (error != 0 || req->newptr == NULL)
		goto out;
	mc = (int64_t)value - CTF_ZERO_MK;
	value = (mc + (mc < 0 ? -500 : 500)) / 1000;
	if (arg2 == CRIT_HYST) {
		/* The device stores the difference from the critical limit. */
		value = critical - value;
		if (value < 0 || value > HYST_MASK) {
			error = ERANGE;
			goto out;
		}
	} else {
		if (value < (unsigned_format ? 0 : INT8_MIN) ||
		    value > (unsigned_format ? UINT8_MAX : INT8_MAX)) {
			error = ERANGE;
			goto out;
		}
		error = ctf_read_byte(dev, CONFIG, &config);
		if (error != 0)
			goto out;
		if ((config & CONFIG_CRIT_RW) == 0) {
			error = EPERM;
			goto out;
		}
	}
	error = ctf_write_byte(dev, arg2, value);
out:
	sx_xunlock(&sc->lock);
	return (error);
}

static int
ctf_interval(SYSCTL_HANDLER_ARGS)
{
	/* Conversion rates in millihertz, in register order (table 11). */
	static const int rates[] = {
		50, 100, 204, 406, 1000, 1626, 3257, 6494, 9303
	};
	device_t dev = arg1;
	struct ctf_softc *sc = device_get_softc(dev);
	int best, diff, error, i, ms;
	uint8_t rate;

	sx_xlock(&sc->lock);
	error = ctf_read_byte(dev, CONV_RATE, &rate);
	if (error != 0)
		goto out;
	/* All codes above the last distinct rate select the fastest one. */
	rate = MIN(rate, nitems(rates) - 1);
	ms = (1000000 + rates[rate] / 2) / rates[rate];
	error = sysctl_handle_int(oidp, &ms, 0, req);
	if (error != 0 || req->newptr == NULL)
		goto out;
	if (ms < 0) {
		error = EINVAL;
		goto out;
	}
	best = INT_MAX;
	for (i = 0; i < nitems(rates); i++) {
		diff = abs(ms - (1000000 + rates[i] / 2) / rates[i]);
		if (diff < best) {
			best = diff;
			rate = i;
		}
	}
	error = ctf_write_byte(dev, CONV_RATE, rate);
out:
	sx_xunlock(&sc->lock);
	return (error);
}

static int
ctf_alarms(SYSCTL_HANDLER_ARGS)
{
	device_t dev = arg1;
	struct ctf_softc *sc = device_get_softc(dev);
	uint8_t status;
	int alarms, error;

	/* Reading the register acknowledges latched alarms. */
	alarms = 0;
	if (req->oldptr != NULL && req->oldlen >= sizeof(alarms)) {
		sx_xlock(&sc->lock);
		error = ctf_read_byte(dev, ALERT_STATUS, &status);
		sx_xunlock(&sc->lock);
		if (error != 0)
			return (error);
		alarms = status & (ALERT_LOCAL_HI | ALERT_REMOTE_HI |
		    ALERT_REMOTE_LO | ALERT_FAULT | ALERT_CRIT | ALERT_TACH);
	}
	return (sysctl_handle_int(oidp, &alarms, 0, req));
}

#ifdef DEV_FDT_THERMAL
#define	CTF_COOLER_IDLE	(-1)

/* Save the firmware or user setting on the first cooling request. */
static int
ctf_cooling_set(device_t dev, u_int target)
{
	struct ctf_softc *sc = device_get_softc(dev);
	struct ctf_pwm pwm;
	int error;

	sx_assert(&sc->lock, SA_XLOCKED);
	if (sc->managed && sc->state == (int)target)
		return (0);
	error = ctf_pwm_config(dev, &pwm);
	if (error != 0)
		return (error);
	if (!sc->managed) {
		sc->saved_auto = (pwm.config & PWM_MANUAL) == 0;
		if (!sc->saved_auto) {
			error = ctf_read_byte(dev, PWM_VALUE, &sc->saved_duty);
			if (error != 0)
				return (error);
		}
		sc->managed = true;
	}
	if ((pwm.config & PWM_MANUAL) == 0) {
		error = ctf_write_byte(dev, FAN_CONFIG, pwm.config | PWM_MANUAL);
		if (error != 0)
			return (error);
	}
	error = ctf_write_pwm(dev, PWM_VALUE, ctf_pwm_scale(&pwm), target);
	if (error == 0)
		sc->state = target;
	return (error);
}

static int
ctf_cooling_release(device_t dev)
{
	struct ctf_softc *sc = device_get_softc(dev);
	uint8_t config;
	int error;

	sx_assert(&sc->lock, SA_XLOCKED);
	if (!sc->managed)
		return (0);
	if (sc->saved_auto) {
		error = ctf_read_byte(dev, FAN_CONFIG, &config);
		if (error == 0)
			error = ctf_write_byte(dev, FAN_CONFIG,
			    config & ~PWM_MANUAL);
	} else
		error = ctf_write_byte(dev, PWM_VALUE, sc->saved_duty);
	if (error == 0) {
		sc->managed = false;
		sc->state = CTF_COOLER_IDLE;
	}
	return (error);
}

static void
ctf_schedule(struct ctf_softc *sc)
{

	taskqueue_enqueue_timeout_sbt(taskqueue_thread, &sc->poll,
	    sc->cooler.interval * SBT_1MS, 0, 0);
}

static void
ctf_cooling_poll(void *arg, int pending)
{
	device_t dev = arg;
	struct ctf_softc *sc = device_get_softc(dev);
	u_int target;
	int error;

	error = fdt_thermal_poll(&sc->cooler, &target);
	sx_xlock(&sc->lock);
	if (error == 0) {
		if (sc->cooler.active == 0)
			error = ctf_cooling_release(dev);
		else
			error = ctf_cooling_set(dev, target);
	}
	if (error != 0) {
		sc->errors++;
		/* A failed write may still have changed the duty register. */
		sc->state = CTF_COOLER_IDLE;
		(void)ctf_cooling_set(dev, UINT8_MAX);
	}
	sx_xunlock(&sc->lock);
	ctf_schedule(sc);
}

static void
ctf_cooling_init(device_t dev, struct sysctl_oid_list *tree)
{
	struct ctf_softc *sc = device_get_softc(dev);
	phandle_t node;
	pcell_t cells;
	int error;

	node = ofw_bus_get_node(dev);
	if (!OF_hasprop(node, "#cooling-cells"))
		return;
	if (OF_getencprop(node, "#cooling-cells", &cells, sizeof(cells)) !=
	    sizeof(cells) || cells != 2) {
		device_printf(dev, "Invalid #cooling-cells\n");
		return;
	}
	error = fdt_thermal_bind(&sc->cooler, dev, UINT8_MAX);
	if (error != 0) {
		if (error != ENXIO)
			device_printf(dev, "Cannot bind cooling maps: %d\n",
			    error);
		return;
	}
	sc->state = CTF_COOLER_IDLE;
	SYSCTL_ADD_INT(&sc->sysctls, tree, OID_AUTO, "cooling_state",
	    CTLFLAG_RD, &sc->state, 0, "Thermal duty (0 to 255, -1 when idle)");
	SYSCTL_ADD_UINT(&sc->sysctls, tree, OID_AUTO, "cooling_errors",
	    CTLFLAG_RD, &sc->errors, 0, "Failed sensor or fan transactions");
	SYSCTL_ADD_UINT(&sc->sysctls, tree, OID_AUTO, "cooling_maps",
	    CTLFLAG_RD, &sc->cooler.maps, 0, "Bound cooling maps");
	TIMEOUT_TASK_INIT(taskqueue_thread, &sc->poll, 0, ctf_cooling_poll, dev);
	ctf_schedule(sc);
}

static int
ctf_cooling_stop(device_t dev)
{
	struct ctf_softc *sc = device_get_softc(dev);
	int error;

	if (sc->cooler.maps == 0)
		return (0);
	taskqueue_drain_timeout(taskqueue_thread, &sc->poll);
	sx_xlock(&sc->lock);
	error = ctf_cooling_release(dev);
	sx_xunlock(&sc->lock);
	return (error);
}
#endif

static int
ctf_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev) ||
	    !ofw_bus_is_compatible(dev, "sensylink,ctf2301"))
		return (ENXIO);
	device_set_desc(dev, "Sensylink CTF2301 temperature monitor");
	return (BUS_PROBE_DEFAULT);
}

static int
ctf_attach(device_t dev)
{
	struct ctf_softc *sc = device_get_softc(dev);
	struct sysctl_oid_list *tree;
	struct sysctl_ctx_list *ctx;
	phandle_t node;
	uint16_t v;
	uint8_t config, original;
	int error;

	error = ctf_read(dev, LOCAL_HI, LOCAL_LO, &v);
	if (error != 0)
		return (error);
	error = ctf_read_byte(dev, CONFIG, &original);
	if (error != 0)
		return (error);
	config = original & ~CONFIG_STANDBY;
	/* ALERT and TACH share a pin.  Keep a wired interrupt available. */
	node = ofw_bus_get_node(dev);
	if (!OF_hasprop(node, "interrupts") &&
	    !OF_hasprop(node, "interrupts-extended"))
		config |= CONFIG_TACH;
	sc->config_changes = config ^ original;
	if (sc->config_changes != 0) {
		error = ctf_write_byte(dev, CONFIG, config);
		if (error != 0)
			return (error);
	}
	sx_init(&sc->lock, "CTF2301");
	ctx = &sc->sysctls;
	sysctl_ctx_init(ctx);
	tree = SYSCTL_CHILDREN(device_get_sysctl_tree(dev));
	SYSCTL_ADD_PROC(ctx, tree, OID_AUTO, "alarms",
	    CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_MPSAFE | CTLFLAG_SKIP, dev, 0,
	    ctf_alarms, "I", "Latched alarms (read clears): bit 0 fan, "
	    "1 critical, 2 diode fault, 3 remote low, 4 remote high, "
	    "6 local high");
	SYSCTL_ADD_PROC(ctx, tree, OID_AUTO, "update_interval",
	    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_MPSAFE, dev, 0,
	    ctf_interval, "I", "Conversion interval in milliseconds");
	SYSCTL_ADD_PROC(ctx, tree, OID_AUTO, "local",
	    CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_MPSAFE, dev, LOCAL_HI,
	    ctf_temperature, "IK3", "Local temperature");
	SYSCTL_ADD_PROC(ctx, tree, OID_AUTO, "remote",
	    CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_MPSAFE, dev, REMOTE_HI,
	    ctf_temperature, "IK3", "Remote diode temperature");
	SYSCTL_ADD_PROC(ctx, tree, OID_AUTO, "local_max",
	    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_MPSAFE, dev, LOCAL_MAX_HI,
	    ctf_limit, "IK3", "Local high temperature limit");
	SYSCTL_ADD_PROC(ctx, tree, OID_AUTO, "remote_max",
	    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_MPSAFE, dev, REMOTE_MAX_HI,
	    ctf_limit, "IK3", "Remote high temperature limit");
	SYSCTL_ADD_PROC(ctx, tree, OID_AUTO, "remote_min",
	    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_MPSAFE, dev, REMOTE_MIN_HI,
	    ctf_limit, "IK3", "Remote low temperature limit");
	SYSCTL_ADD_PROC(ctx, tree, OID_AUTO, "remote_offset",
	    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_MPSAFE, dev, REMOTE_OFF_HI,
	    ctf_limit, "I", "Remote diode offset in millidegrees Celsius");
	if ((config & CONFIG_CRIT_RW) != 0)
		SYSCTL_ADD_PROC(ctx, tree, OID_AUTO, "remote_crit",
		    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_MPSAFE, dev, REMOTE_CRIT,
		    ctf_critical, "IK3", "Remote critical limit");
	else
		SYSCTL_ADD_PROC(ctx, tree, OID_AUTO, "remote_crit",
		    CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_MPSAFE, dev, REMOTE_CRIT,
		    ctf_critical, "IK3", "Remote critical limit");
	SYSCTL_ADD_PROC(ctx, tree, OID_AUTO, "remote_crit_hyst",
	    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_MPSAFE, dev, CRIT_HYST,
	    ctf_critical, "IK3", "Remote critical alarm release temperature");
	SYSCTL_ADD_PROC(ctx, tree, OID_AUTO, "pwm",
	    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_MPSAFE, dev, PWM_VALUE,
	    ctf_pwm, "I", "Fan duty cycle (0 to 255), writable in manual mode");
	SYSCTL_ADD_PROC(ctx, tree, OID_AUTO, "pwm_freq",
	    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_MPSAFE, dev, PWM_FREQ,
	    ctf_pwm, "I", "Fan PWM frequency in Hz, writable in manual mode");
	ctf_add_curve(dev, ctx, tree);
	if ((config & CONFIG_TACH) != 0) {
		SYSCTL_ADD_PROC(ctx, tree, OID_AUTO, "fan_rpm",
		    CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_MPSAFE, dev, TACH_LO,
		    ctf_fan, "I", "Fan speed in RPM");
		SYSCTL_ADD_PROC(ctx, tree, OID_AUTO, "fan_min",
		    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_MPSAFE, dev,
		    TACH_LIMIT_LO, ctf_fan, "I", "Low fan speed limit in RPM");
	}
#ifdef DEV_FDT_THERMAL
	ctf_cooling_init(dev, tree);
#endif
	return (0);
}

static int
ctf_detach(device_t dev)
{
	struct ctf_softc *sc = device_get_softc(dev);
	uint8_t config;
	int error;

#ifdef DEV_FDT_THERMAL
	error = ctf_cooling_stop(dev);
	if (error != 0) {
		ctf_schedule(sc);
		return (error);
	}
#endif
	error = sysctl_ctx_free(&sc->sysctls);
	if (error != 0) {
#ifdef DEV_FDT_THERMAL
		if (sc->cooler.maps != 0)
			ctf_schedule(sc);
#endif
		return (error);
	}
#ifdef DEV_FDT_THERMAL
	fdt_thermal_unbind(&sc->cooler);
#endif
	if (sc->config_changes != 0) {
		error = ctf_read_byte(dev, CONFIG, &config);
		if (error == 0) {
			config &= ~(sc->config_changes & CONFIG_TACH);
			config |= sc->config_changes & CONFIG_STANDBY;
			error = ctf_write_byte(dev, CONFIG, config);
		}
		if (error != 0)
			device_printf(dev, "Cannot restore configuration: %d\n",
			    error);
	}
	sx_destroy(&sc->lock);
	return (0);
}

static device_method_t ctf_methods[] = {
	DEVMETHOD(device_probe,		ctf_probe),
	DEVMETHOD(device_attach,	ctf_attach),
	DEVMETHOD(device_detach,	ctf_detach),
#ifdef DEV_FDT_THERMAL
	DEVMETHOD(device_shutdown,	ctf_cooling_stop),
#endif
	DEVMETHOD_END
};
static driver_t ctf_driver = {
	"ctf2301", ctf_methods, sizeof(struct ctf_softc)
};
DRIVER_MODULE(ctf2301, iicbus, ctf_driver, 0, 0);
