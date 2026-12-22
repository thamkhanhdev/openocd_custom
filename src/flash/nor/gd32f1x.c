// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * GigaDevice GD32F130 / GD32F150 / GD32F170 / GD32F190 NOR Flash driver
 *
 * Register layout and programming sequences follow the GD32F1x0 user
 * manual, chapter 2 (FMC).
 */

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include "imp.h"
#include <helper/binarybuffer.h>
#include <helper/time_support.h>
#include <target/algorithm.h>
#include <target/armv7m.h>
#include <target/register.h>

#define GD32_FMC_BASE       0x40022000
#define GD32_FMC_WS         (GD32_FMC_BASE + 0x00)
#define GD32_FMC_KEY        (GD32_FMC_BASE + 0x04)
#define GD32_FMC_OBKEY      (GD32_FMC_BASE + 0x08)
#define GD32_FMC_STAT       (GD32_FMC_BASE + 0x0C)
#define GD32_FMC_CTL        (GD32_FMC_BASE + 0x10)
#define GD32_FMC_ADDR       (GD32_FMC_BASE + 0x14)
#define GD32_FMC_OBSTAT     (GD32_FMC_BASE + 0x1C)
#define GD32_FMC_WP         (GD32_FMC_BASE + 0x20)

#define GD32_RCU_CFG0       0x40021004
#define RCU_CFG0_SCS_MASK   0x3
#define RCU_CFG0_SCSS_MASK  0xC

#define GD32_DHCSR          0xE000EDF0
#define DHCSR_S_LOCKUP      (1U << 19)

#define FMC_KEY1            0x45670123
#define FMC_KEY2            0xCDEF89AB

#define FMC_STAT_BUSY       (1 << 0)
#define FMC_STAT_PGERR      (1 << 2)
#define FMC_STAT_WPERR      (1 << 4)
#define FMC_STAT_ENDF       (1 << 5)
#define FMC_STAT_FLAGS      (FMC_STAT_PGERR | FMC_STAT_WPERR | FMC_STAT_ENDF)

#define FMC_CTL_PG          (1 << 0)
#define FMC_CTL_PER         (1 << 1)
#define FMC_CTL_MER         (1 << 2)
#define FMC_CTL_OBPG        (1 << 4)
#define FMC_CTL_OBER        (1 << 5)
#define FMC_CTL_START       (1 << 6)
#define FMC_CTL_LK          (1 << 7)
#define FMC_CTL_OBWEN       (1 << 9)
#define FMC_CTL_OBRLD       (1 << 13)

/* Memory density register: [15:0] = flash size in KB, [31:16] = SRAM size in KB */
#define GD32_DENSITY_REG    0x1FFFF7E0
#define GD32_PAGE_SIZE      1024

#define GD32_OB_BASE        0x1FFFF800
#define GD32_WRITE_BUF_MAX  1024
#define GD32_WRITE_BUF_MIN  64

struct gd32f1x_flash_bank {
	bool probed;
};

/* ------------------------------------------------------------------ */
/* Low level helpers                                                   */
/* ------------------------------------------------------------------ */

static int gd32f1x_clear_status(struct target *target)
{
	return target_write_u32(target, GD32_FMC_STAT, FMC_STAT_FLAGS);
}

/*
 * Wait for BUSY to clear, then translate WPERR/PGERR into an OpenOCD error
 * and clear the (write-1-to-clear) flags.  timeout_ms is real milliseconds.
 */
static int gd32f1x_wait_status_busy(struct target *target, int timeout_ms)
{
	uint32_t status = 0;
	int retval;
	int64_t start = timeval_ms();

	for (;;) {
		retval = target_read_u32(target, GD32_FMC_STAT, &status);
		if (retval != ERROR_OK)
			return retval;

		if ((status & FMC_STAT_BUSY) == 0)
			break;

		if (timeval_ms() - start > timeout_ms) {
			LOG_ERROR("GD32F1x: timed out waiting for flash");
			return ERROR_FLASH_BUSY;
		}
		alive_sleep(1);
	}

	retval = ERROR_OK;
	if (status & FMC_STAT_WPERR) {
		LOG_ERROR("GD32F1x: device is write protected");
		retval = ERROR_FLASH_PROTECTED;
	} else if (status & FMC_STAT_PGERR) {
		LOG_ERROR("GD32F1x: flash programming error (target not blank?)");
		retval = ERROR_FLASH_OPERATION_FAILED;
	}

	if (status & FMC_STAT_FLAGS) {
		int r2 = gd32f1x_clear_status(target);
		if (retval == ERROR_OK)
			retval = r2;
	}

	return retval;
}

static int gd32f1x_set_core_reg(struct target *target, const char *name, uint32_t value)
{
	struct reg *reg = register_get_by_name(target->reg_cache, name, true);
	if (!reg)
		return ERROR_FAIL;

	uint8_t buf[4];
	buf_set_u32(buf, 0, 32, value);
	return reg->type->set(reg, buf);
}

/*
 * Get the target into a state where flash algorithms can run.
 *
 * The core registers are only touched when the core is really in LOCKUP
 * (blank flash after reset => vector fetch fault => lockup).  Touching
 * PC/SP/xPSR unconditionally changes the user's debug state (a later
 * "resume" would jump to the dummy address).
 */
static void gd32f1x_prepare_core(struct target *target)
{
	uint32_t dhcsr = 0;

	if (target_read_u32(target, GD32_DHCSR, &dhcsr) != ERROR_OK)
		return;

	if (dhcsr & DHCSR_S_LOCKUP) {
		LOG_WARNING("GD32F1x: core in lockup, forcing a sane PC/SP/xPSR");
		gd32f1x_set_core_reg(target, "xPSR", 0x01000000);
		gd32f1x_set_core_reg(target, "pc", 0x20000000);
		gd32f1x_set_core_reg(target, "sp", 0x20001000);
	}
}

/*
 * Run the FMC from the 8 MHz IRC8M with zero wait states.  Only the SCS
 * field is changed, so PLL/prescaler configuration of the application is
 * left alone.
 */
static void gd32f1x_prepare_clock(struct target *target)
{
	uint32_t cfg0 = 0;

	if (target_read_u32(target, GD32_RCU_CFG0, &cfg0) != ERROR_OK)
		return;

	if (cfg0 & RCU_CFG0_SCSS_MASK) {
		cfg0 &= ~RCU_CFG0_SCS_MASK;
		target_write_u32(target, GD32_RCU_CFG0, cfg0);
		for (int i = 0; i < 50; i++) {
			if (target_read_u32(target, GD32_RCU_CFG0, &cfg0) != ERROR_OK ||
			    !(cfg0 & RCU_CFG0_SCSS_MASK))
				break;
			alive_sleep(1);
		}
	}
	target_write_u32(target, GD32_FMC_WS, 0x00000000);
}

static int gd32f1x_unlock(struct target *target)
{
	uint32_t ctl = 0;
	int retval;

	gd32f1x_prepare_core(target);
	gd32f1x_prepare_clock(target);

	retval = gd32f1x_clear_status(target);
	if (retval != ERROR_OK)
		return retval;

	/*
	 * Only send the key sequence if the controller is locked: a key write
	 * to an already unlocked FMC is a "wrong operation" and re-locks it.
	 */
	retval = target_read_u32(target, GD32_FMC_CTL, &ctl);
	if (retval == ERROR_OK && !(ctl & FMC_CTL_LK))
		return ERROR_OK;

	retval = target_write_u32(target, GD32_FMC_KEY, FMC_KEY1);
	if (retval != ERROR_OK)
		return retval;
	retval = target_write_u32(target, GD32_FMC_KEY, FMC_KEY2);
	if (retval != ERROR_OK)
		return retval;

	retval = target_read_u32(target, GD32_FMC_CTL, &ctl);
	if (retval != ERROR_OK)
		return retval;

	if (ctl & FMC_CTL_LK) {
		LOG_ERROR("GD32F1x: failed to unlock flash (FMC_CTL=0x%08" PRIx32 ")", ctl);
		return ERROR_FLASH_OPERATION_FAILED;
	}

	return ERROR_OK;
}

static int gd32f1x_lock(struct target *target)
{
	return target_write_u32(target, GD32_FMC_CTL, FMC_CTL_LK);
}

FLASH_BANK_COMMAND_HANDLER(gd32f1x_flash_bank_command)
{
	if (CMD_ARGC < 6)
		return ERROR_COMMAND_SYNTAX_ERROR;

	struct gd32f1x_flash_bank *info = malloc(sizeof(struct gd32f1x_flash_bank));
	if (!info)
		return ERROR_FAIL;

	info->probed = false;
	bank->driver_priv = info;
	bank->write_start_alignment = 4;
	bank->write_end_alignment = 4;

	return ERROR_OK;
}

/* Returns PLEVEL (0 none, 1 low, 3 high) or -1 if FMC_OBSTAT cannot be read */
static int gd32f1x_get_plevel(struct target *target)
{
	uint32_t obstat = 0;

	if (target_read_u32(target, GD32_FMC_OBSTAT, &obstat) != ERROR_OK)
		return -1;
	return (obstat >> 1) & 3;
}

static void gd32f1x_report_protection(struct target *target)
{
	int plevel = gd32f1x_get_plevel(target);

	if (plevel > 0)
		LOG_ERROR("GD32F1x: chip is read-protected (PLEVEL=%d): debug erase/program "
			  "is refused. Run 'gd32f1x unlock 0', then power-cycle the board", plevel);
}

/* ------------------------------------------------------------------ */
/* Erase                                                               */
/* ------------------------------------------------------------------ */

static int gd32f1x_erase(struct flash_bank *bank, unsigned int first, unsigned int last)
{
	struct target *target = bank->target;
	int retval;

	if (target->state != TARGET_HALTED) {
		LOG_ERROR("Target not halted");
		return ERROR_TARGET_NOT_HALTED;
	}

	if (first > last || last >= bank->num_sectors)
		return ERROR_FLASH_SECTOR_INVALID;

	retval = gd32f1x_unlock(target);
	if (retval != ERROR_OK)
		return retval;

	for (unsigned int i = first; i <= last; i++) {
		uint32_t page_addr = bank->base + bank->sectors[i].offset;

		/* No operation may be pending before a new command is issued */
		retval = gd32f1x_wait_status_busy(target, 500);
		if (retval != ERROR_OK)
			break;

		retval = target_write_u32(target, GD32_FMC_CTL, FMC_CTL_PER);
		if (retval != ERROR_OK)
			break;
		retval = target_write_u32(target, GD32_FMC_ADDR, page_addr);
		if (retval != ERROR_OK)
			break;
		retval = target_write_u32(target, GD32_FMC_CTL, FMC_CTL_PER | FMC_CTL_START);
		if (retval != ERROR_OK)
			break;

		retval = gd32f1x_wait_status_busy(target, 1000);
		target_write_u32(target, GD32_FMC_CTL, 0);
		if (retval != ERROR_OK) {
			LOG_ERROR("GD32F1x: failed to erase page %u at 0x%08" PRIx32, i, page_addr);
			if (retval == ERROR_FLASH_OPERATION_FAILED)
				gd32f1x_report_protection(target);
			break;
		}
	}

	gd32f1x_clear_status(target);
	gd32f1x_lock(target);

	return retval;
}

/* ------------------------------------------------------------------ */
/* Write                                                               */
/* ------------------------------------------------------------------ */

static int gd32f1x_write(struct flash_bank *bank, const uint8_t *buffer,
			 uint32_t offset, uint32_t count)
{
	struct target *target = bank->target;
	struct working_area *write_algorithm = NULL;
	struct working_area *source = NULL;
	uint32_t address = bank->base + offset;
	struct reg_param reg_params[4];
	struct armv7m_algorithm armv7m_info = {
		.common_magic = ARMV7M_COMMON_MAGIC,
		.core_mode = ARM_MODE_THREAD,
	};
	int retval;

	if (target->state != TARGET_HALTED) {
		LOG_ERROR("Target not halted");
		return ERROR_TARGET_NOT_HALTED;
	}

	if (offset & 3) {
		LOG_ERROR("GD32F1x: write offset 0x%08" PRIx32 " is not word aligned", offset);
		return ERROR_FLASH_DST_BREAKS_ALIGNMENT;
	}

	/*
	 * Thumb-1 word program loop (38 bytes).
	 * r0 = FMC base (0x40022000), r1 = flash dst, r2 = SRAM src, r3 = words
	 * returns FMC_STAT of the last word in r0.
	 */
	static const uint8_t gd32f1x_sync_write_code[] = {
		0x72, 0xb6,             /* cpsid i                 */
		0x01, 0x25,             /* movs  r5, #0x01         */
		0x05, 0x61,             /* str   r5, [r0, #16]     ; CTL = PG */
		0x14, 0x68,             /* loop: ldr r4, [r2]      */
		0x0c, 0x60,             /* str   r4, [r1]          */
		0xc4, 0x68,             /* busy: ldr r4, [r0, #12] ; STAT */
		0x01, 0x25,             /* movs  r5, #0x01         */
		0x2c, 0x42,             /* tst   r4, r5            ; BUSY */
		0xfb, 0xd1,             /* bne   busy              */
		0x34, 0x25,             /* movs  r5, #0x34         */
		0xc5, 0x60,             /* str   r5, [r0, #12]     ; clear ENDF/WPERR/PGERR */
		0x14, 0x25,             /* movs  r5, #0x14         */
		0x2c, 0x42,             /* tst   r4, r5            ; WPERR|PGERR */
		0x03, 0xd1,             /* bne   exit              */
		0x04, 0x32,             /* adds  r2, #4            */
		0x04, 0x31,             /* adds  r1, #4            */
		0x01, 0x3b,             /* subs  r3, #1            */
		0xf0, 0xd1,             /* bne   loop              */
		0x00, 0x25,             /* exit: movs r5, #0       */
		0x05, 0x61,             /* str   r5, [r0, #16]     ; CTL = 0 */
		0x20, 0x46,             /* mov   r0, r4            */
		0x00, 0xbe              /* bkpt  #0                */
	};

	if (count == 0)
		return ERROR_OK;

	/* Pad the tail to a whole word with 0xFF (no-op for erased flash) */
	uint32_t words_remaining = (count + 3) / 4;
	uint32_t padded_size = words_remaining * 4;
	uint8_t *padded_buf = malloc(padded_size);
	if (!padded_buf)
		return ERROR_FAIL;

	memset(padded_buf, 0xFF, padded_size);
	memcpy(padded_buf, buffer, count);

	retval = gd32f1x_unlock(target);
	if (retval != ERROR_OK) {
		free(padded_buf);
		return retval;
	}

	if (target_alloc_working_area(target, sizeof(gd32f1x_sync_write_code),
				      &write_algorithm) != ERROR_OK) {
		retval = ERROR_TARGET_RESOURCE_NOT_AVAILABLE;
		goto cleanup;
	}

	retval = target_write_buffer(target, write_algorithm->address,
				     sizeof(gd32f1x_sync_write_code), gd32f1x_sync_write_code);
	if (retval != ERROR_OK)
		goto cleanup;

	/* Largest SRAM staging buffer that fits, halving until it does */
	uint32_t buffer_size = GD32_WRITE_BUF_MAX;
	while (target_alloc_working_area(target, buffer_size, &source) != ERROR_OK) {
		buffer_size /= 2;
		if (buffer_size < GD32_WRITE_BUF_MIN) {
			LOG_ERROR("GD32F1x: not enough working area for the write buffer");
			source = NULL;
			retval = ERROR_TARGET_RESOURCE_NOT_AVAILABLE;
			goto cleanup;
		}
	}

	init_reg_param(&reg_params[0], "r0", 32, PARAM_IN_OUT);
	init_reg_param(&reg_params[1], "r1", 32, PARAM_OUT);
	init_reg_param(&reg_params[2], "r2", 32, PARAM_OUT);
	init_reg_param(&reg_params[3], "r3", 32, PARAM_OUT);

	uint32_t buf_offset = 0;
	while (words_remaining > 0) {
		uint32_t chunk_words = source->size / 4;
		if (chunk_words > words_remaining)
			chunk_words = words_remaining;

		retval = target_write_buffer(target, source->address,
					     chunk_words * 4, padded_buf + buf_offset);
		if (retval != ERROR_OK)
			break;

		buf_set_u32(reg_params[0].value, 0, 32, GD32_FMC_BASE);
		buf_set_u32(reg_params[1].value, 0, 32, address);
		buf_set_u32(reg_params[2].value, 0, 32, source->address);
		buf_set_u32(reg_params[3].value, 0, 32, chunk_words);

		retval = target_run_algorithm(target, 0, NULL, 4, reg_params,
					      write_algorithm->address, 0,
					      5000, &armv7m_info);
		if (retval != ERROR_OK) {
			LOG_ERROR("GD32F1x: write algorithm failed at 0x%08" PRIx32, address);
			break;
		}

		uint32_t status = buf_get_u32(reg_params[0].value, 0, 32);
		if (status & FMC_STAT_WPERR) {
			LOG_ERROR("GD32F1x: write-protected page near 0x%08" PRIx32
				  " (FMC_STAT=0x%08" PRIx32 ")", address, status);
			retval = ERROR_FLASH_PROTECTED;
			break;
		}
		if (status & FMC_STAT_PGERR) {
			LOG_ERROR("GD32F1x: flash write failed near 0x%08" PRIx32
				  " (FMC_STAT=0x%08" PRIx32 "), page not erased?", address, status);
			retval = ERROR_FLASH_OPERATION_FAILED;
			gd32f1x_report_protection(target);
			break;
		}

		words_remaining -= chunk_words;
		address += chunk_words * 4;
		buf_offset += chunk_words * 4;
	}

	for (int i = 0; i < 4; i++)
		destroy_reg_param(&reg_params[i]);

cleanup:
	if (source)
		target_free_working_area(target, source);
	if (write_algorithm)
		target_free_working_area(target, write_algorithm);

	gd32f1x_wait_status_busy(target, 100);
	target_write_u32(target, GD32_FMC_CTL, 0);
	gd32f1x_lock(target);
	free(padded_buf);
	return retval;
}

/* ------------------------------------------------------------------ */
/* Probe                                                               */
/* ------------------------------------------------------------------ */

static int gd32f1x_probe(struct flash_bank *bank)
{
	struct gd32f1x_flash_bank *info = bank->driver_priv;
	struct target *target = bank->target;
	uint32_t density = 0;
	uint32_t flash_size_kb;

	info->probed = false;

	if (target_read_u32(target, GD32_DENSITY_REG, &density) != ERROR_OK) {
		LOG_WARNING("GD32F1x: cannot read flash density, assuming 64 KB");
		flash_size_kb = 64;
	} else {
		flash_size_kb = density & 0xFFFF;
		if (flash_size_kb == 0 || flash_size_kb > 128) {
			LOG_WARNING("GD32F1x: implausible flash density %" PRIu32 " KB, assuming 64 KB",
				    flash_size_kb);
			flash_size_kb = 64;
		}
	}

	LOG_INFO("GD32F1x: detected %" PRIu32 " KB Flash, %" PRIu32 " KB SRAM",
		 flash_size_kb, density >> 16);

	unsigned int num_pages = (flash_size_kb * 1024) / GD32_PAGE_SIZE;

	free(bank->sectors);
	bank->sectors = NULL;
	bank->base = 0x08000000;
	bank->size = num_pages * GD32_PAGE_SIZE;
	bank->num_sectors = num_pages;
	bank->sectors = alloc_block_array(0, GD32_PAGE_SIZE, num_pages);
	if (!bank->sectors)
		return ERROR_FAIL;

	info->probed = true;
	return ERROR_OK;
}

static int gd32f1x_auto_probe(struct flash_bank *bank)
{
	struct gd32f1x_flash_bank *info = bank->driver_priv;
	return info->probed ? ERROR_OK : gd32f1x_probe(bank);
}

/* ------------------------------------------------------------------ */
/* Commands                                                            */
/* ------------------------------------------------------------------ */

COMMAND_HANDLER(gd32f1x_handle_mass_erase_command)
{
	if (CMD_ARGC < 1)
		return ERROR_COMMAND_SYNTAX_ERROR;

	struct flash_bank *bank;
	int retval = CALL_COMMAND_HANDLER(flash_command_get_bank, 0, &bank);
	if (retval != ERROR_OK)
		return retval;

	if (bank->num_sectors == 0)
		return ERROR_FLASH_BANK_NOT_PROBED;

	retval = gd32f1x_erase(bank, 0, bank->num_sectors - 1);
	if (retval == ERROR_OK)
		command_print(CMD, "gd32f1x mass erase complete");
	return retval;
}

static void gd32f1x_dump_ob(struct command_invocation *cmd, struct target *target, const char *tag)
{
	uint32_t obstat = 0, w[3] = { 0, 0, 0 };
	int r0 = target_read_u32(target, GD32_FMC_OBSTAT, &obstat);
	int r1 = target_read_u32(target, GD32_OB_BASE + 0, &w[0]);
	int r2 = target_read_u32(target, GD32_OB_BASE + 4, &w[1]);
	int r3 = target_read_u32(target, GD32_OB_BASE + 8, &w[2]);

	command_print(cmd, "[%s] FMC_OBSTAT=%s0x%08" PRIx32 " (PLEVEL=%" PRIu32 " OBERR=%" PRIu32 ")",
		      tag, r0 == ERROR_OK ? "" : "(read failed) ", obstat,
		      (obstat >> 1) & 3, obstat & 1);
	command_print(cmd, "[%s] OB[0x1FFFF800..0B] = %s0x%08" PRIx32 " 0x%08" PRIx32 " 0x%08" PRIx32,
		      tag, (r1 | r2 | r3) == ERROR_OK ? "" : "(read failed) ", w[0], w[1], w[2]);
}

/* Unlock FMC_CTL (only if locked) and the option byte area (OBWEN) */
static int gd32f1x_unlock_ob(struct target *target)
{
	uint32_t ctl = 0;
	bool read_ok = (target_read_u32(target, GD32_FMC_CTL, &ctl) == ERROR_OK);

	if (!read_ok || (ctl & FMC_CTL_LK)) {
		target_write_u32(target, GD32_FMC_KEY, FMC_KEY1);
		target_write_u32(target, GD32_FMC_KEY, FMC_KEY2);
	}
	if (!read_ok || !(ctl & FMC_CTL_OBWEN)) {
		target_write_u32(target, GD32_FMC_OBKEY, FMC_KEY1);
		target_write_u32(target, GD32_FMC_OBKEY, FMC_KEY2);
	}

	if (target_read_u32(target, GD32_FMC_CTL, &ctl) == ERROR_OK &&
	    ((ctl & FMC_CTL_LK) || !(ctl & FMC_CTL_OBWEN))) {
		LOG_ERROR("GD32F1x: option byte unlock failed (FMC_CTL=0x%08" PRIx32 ")", ctl);
		return ERROR_FLASH_OPERATION_FAILED;
	}
	return ERROR_OK;
}

/*
 * Option byte image: the SPC pair first, then USER/DATA/WP at their defaults
 * (each value byte followed by its complement byte), 0x800..0x80B.
 */
#define GD32_SPC_NONE       0x5AA5	/* SPC=0xA5, SPC_N=0x5A: no protection */
#define GD32_SPC_LOW        0x44BB	/* SPC=0xBB, SPC_N=0x44: protection level low (reversible) */
#define GD32_OB_DEFAULT_HW  0x00FF

static void gd32f1x_ob_image(uint16_t spc, uint32_t words[3])
{
	words[0] = ((uint32_t)GD32_OB_DEFAULT_HW << 16) | spc;
	words[1] = ((uint32_t)GD32_OB_DEFAULT_HW << 16) | GD32_OB_DEFAULT_HW;
	words[2] = words[1];
}

/* Program one halfword of the option bytes and verify it by read-back */
static bool gd32f1x_ob_write_half(struct target *target, uint32_t addr, uint16_t value)
{
	uint16_t readback = 0;

	/* The write status is unreliable on ST-Link, so judge by read-back */
	target_write_u16(target, addr, value);
	alive_sleep(5);
	gd32f1x_wait_status_busy(target, 500);

	for (int attempt = 0; attempt < 3; attempt++) {
		if (target_read_u16(target, addr, &readback) == ERROR_OK && readback == value)
			return true;
		alive_sleep(5);
	}
	return false;
}

/* Erase the option byte block */
static int gd32f1x_ob_erase(struct target *target)
{
	int retval = gd32f1x_unlock_ob(target);
	if (retval != ERROR_OK)
		return retval;

	gd32f1x_clear_status(target);
	retval = gd32f1x_wait_status_busy(target, 500);
	if (retval != ERROR_OK)
		return retval;

	target_write_u32(target, GD32_FMC_CTL, FMC_CTL_OBER | FMC_CTL_OBWEN);
	target_write_u32(target, GD32_FMC_CTL, FMC_CTL_OBER | FMC_CTL_OBWEN | FMC_CTL_START);
	retval = gd32f1x_wait_status_busy(target, 2000);
	target_write_u32(target, GD32_FMC_CTL, FMC_CTL_OBWEN);
	return retval;
}

/* Read the option bytes back and compare with the wanted image */
static int gd32f1x_ob_verify(struct command_invocation *cmd, struct target *target, uint16_t spc)
{
	uint32_t want[3];
	int retval = ERROR_OK;

	gd32f1x_ob_image(spc, want);
	for (unsigned int i = 0; i < 3; i++) {
		uint32_t rb = 0;
		target_read_u32(target, GD32_OB_BASE + 4 * i, &rb);
		command_print(cmd, "    OB word %u: want 0x%08" PRIx32 " read 0x%08" PRIx32,
			      i, want[i], rb);
		if (rb != want[i])
			retval = ERROR_FLASH_OPERATION_FAILED;
	}
	return retval;
}

/* Method 0: halfword programs from the debug port, one at a time */
static int gd32f1x_ob_program_halfwords(struct command_invocation *cmd,
					struct target *target, uint16_t spc)
{
	int retval = gd32f1x_unlock_ob(target);
	if (retval != ERROR_OK)
		return retval;

	gd32f1x_clear_status(target);
	target_write_u32(target, GD32_FMC_CTL, FMC_CTL_OBPG | FMC_CTL_OBWEN);

	for (unsigned int i = 0; i < 6; i++) {
		uint16_t v = (i == 0) ? spc : GD32_OB_DEFAULT_HW;
		if (!gd32f1x_ob_write_half(target, GD32_OB_BASE + 2 * i, v)) {
			uint32_t stat = 0, ctl = 0;
			target_read_u32(target, GD32_FMC_STAT, &stat);
			target_read_u32(target, GD32_FMC_CTL, &ctl);
			command_print(cmd, "    halfword %u failed (STAT=0x%08" PRIx32
				      " CTL=0x%08" PRIx32 ")", i, stat, ctl);
			break;
		}
	}
	target_write_u32(target, GD32_FMC_CTL, FMC_CTL_OBWEN);
	return gd32f1x_ob_verify(cmd, target, spc);
}

/* Method 1: the core executes the halfword stores and waits for BUSY after each */
static int gd32f1x_ob_program_cpu(struct command_invocation *cmd,
				  struct target *target, uint16_t spc)
{
	/* r0 = OB base, r1 = SPC halfword, r2 = default halfword, r4 = FMC base */
	static const uint16_t strh[6] = { 0x8001, 0x8042, 0x8082, 0x80c2, 0x8102, 0x8142 };
	uint8_t code[2 * (6 * 5 + 1)];
	size_t n = 0;

#define PUT16(v) do { code[n++] = (v) & 0xFF; code[n++] = ((v) >> 8) & 0xFF; } while (0)
	for (unsigned int i = 0; i < 6; i++) {
		PUT16(strh[i]);		/* strh r1/r2, [r0, #2*i]          */
		PUT16(0x68e5);		/* w: ldr  r5, [r4, #12]  FMC_STAT */
		PUT16(0x2601);		/*    movs r6, #1                  */
		PUT16(0x4235);		/*    tst  r5, r6             BUSY */
		PUT16(0xd1fb);		/*    bne  w                       */
	}
	PUT16(0xbe00);			/* bkpt #0 */
#undef PUT16

	struct working_area *area;
	struct reg_param regs[4];
	struct armv7m_algorithm armv7m_info = {
		.common_magic = ARMV7M_COMMON_MAGIC,
		.core_mode = ARM_MODE_THREAD,
	};

	int retval = gd32f1x_unlock_ob(target);
	if (retval != ERROR_OK)
		return retval;

	if (target_alloc_working_area(target, n, &area) != ERROR_OK)
		return ERROR_TARGET_RESOURCE_NOT_AVAILABLE;

	retval = target_write_buffer(target, area->address, n, code);
	if (retval == ERROR_OK) {
		init_reg_param(&regs[0], "r0", 32, PARAM_OUT);
		init_reg_param(&regs[1], "r1", 32, PARAM_OUT);
		init_reg_param(&regs[2], "r2", 32, PARAM_OUT);
		init_reg_param(&regs[3], "r4", 32, PARAM_OUT);
		buf_set_u32(regs[0].value, 0, 32, GD32_OB_BASE);
		buf_set_u32(regs[1].value, 0, 32, spc);
		buf_set_u32(regs[2].value, 0, 32, GD32_OB_DEFAULT_HW);
		buf_set_u32(regs[3].value, 0, 32, GD32_FMC_BASE);

		gd32f1x_clear_status(target);
		target_write_u32(target, GD32_FMC_CTL, FMC_CTL_OBPG | FMC_CTL_OBWEN);
		retval = target_run_algorithm(target, 0, NULL, 4, regs,
					      area->address, 0, 3000, &armv7m_info);
		for (int i = 0; i < 4; i++)
			destroy_reg_param(&regs[i]);
		command_print(cmd, "    run_algorithm rc=%d", retval);
	}
	target_free_working_area(target, area);

	gd32f1x_wait_status_busy(target, 500);
	target_write_u32(target, GD32_FMC_CTL, FMC_CTL_OBWEN);
	return gd32f1x_ob_verify(cmd, target, spc);
}

/*
 * Erase the option bytes and program the image for the given SPC pair.
 * Every method starts from a freshly erased block: a failed attempt leaves
 * half-programmed cells behind, so the next one would fail with PGERR.
 */
static int gd32f1x_ob_set_spc(struct command_invocation *cmd, struct target *target, uint16_t spc)
{
	int retval = ERROR_FAIL;

	for (unsigned int m = 0; m < 2 && retval != ERROR_OK; m++) {
		command_print(cmd, "method %u: halfword %s", m,
			      m == 0 ? "writes from the debug port" : "stores executed by the core");

		int er = gd32f1x_ob_erase(target);
		if (er != ERROR_OK) {
			command_print(cmd, "    option byte erase failed (rc=%d)", er);
			continue;
		}

		retval = (m == 0) ? gd32f1x_ob_program_halfwords(cmd, target, spc)
				  : gd32f1x_ob_program_cpu(cmd, target, spc);
		command_print(cmd, "    -> %s", retval == ERROR_OK ? "OK" : "failed");
	}
	return retval;
}

/* Shared body of "gd32f1x unlock" and "gd32f1x lock" */
COMMAND_HELPER(gd32f1x_ob_command, uint16_t spc)
{
	if (CMD_ARGC < 1)
		return ERROR_COMMAND_SYNTAX_ERROR;

	struct flash_bank *bank;
	int retval = CALL_COMMAND_HANDLER(flash_command_get_bank, 0, &bank);
	if (retval != ERROR_OK)
		return retval;

	struct target *target = bank->target;
	if (target->state != TARGET_HALTED)
		return ERROR_TARGET_NOT_HALTED;

	gd32f1x_dump_ob(CMD, target, "before");
	retval = gd32f1x_ob_set_spc(CMD, target, spc);
	gd32f1x_dump_ob(CMD, target, "programmed");

	if (retval != ERROR_OK) {
		command_print(CMD, "FAILED: option bytes may be blank or odd, "
			      "send this whole output for analysis");
		return retval;
	}

	/* Reload the option bytes (the chip resets itself) so they take effect */
	target_write_u32(target, GD32_FMC_CTL, FMC_CTL_OBRLD | FMC_CTL_OBWEN);
	alive_sleep(300);
	gd32f1x_dump_ob(CMD, target, "after reload");

	if (spc == GD32_SPC_NONE)
		command_print(CMD, "gd32f1x unlocked (the chip mass-erased the flash). "
			      "Power-cycle the board, then flash.");
	else
		command_print(CMD, "gd32f1x locked (protection level low): debug access to "
			      "flash is refused until 'gd32f1x unlock'. Power-cycle the board.");
	return ERROR_OK;
}

COMMAND_HANDLER(gd32f1x_handle_unlock_command)
{
	return CALL_COMMAND_HANDLER(gd32f1x_ob_command, GD32_SPC_NONE);
}

COMMAND_HANDLER(gd32f1x_handle_lock_command)
{
	return CALL_COMMAND_HANDLER(gd32f1x_ob_command, GD32_SPC_LOW);
}

static const struct command_registration gd32f1x_exec_command_handlers[] = {
	{
		.name = "mass_erase",
		.handler = gd32f1x_handle_mass_erase_command,
		.mode = COMMAND_EXEC,
		.usage = "bank_id",
		.help = "Erase entire flash device",
	},
	{
		.name = "unlock",
		.handler = gd32f1x_handle_unlock_command,
		.mode = COMMAND_EXEC,
		.usage = "bank_id",
		.help = "Remove read protection (the chip then mass-erases the flash)",
	},
	{
		.name = "lock",
		.handler = gd32f1x_handle_lock_command,
		.mode = COMMAND_EXEC,
		.usage = "bank_id",
		.help = "Set protection level low (reversible with 'unlock')",
	},
	COMMAND_REGISTRATION_DONE
};

static const struct command_registration gd32f1x_command_handlers[] = {
	{
		.name = "gd32f1x",
		.mode = COMMAND_ANY,
		.help = "gd32f1x flash command group",
		.usage = "",
		.chain = gd32f1x_exec_command_handlers,
	},
	COMMAND_REGISTRATION_DONE
};

const struct flash_driver gd32f1x_flash = {
	.name = "gd32f1x",
	.commands = gd32f1x_command_handlers,
	.flash_bank_command = gd32f1x_flash_bank_command,
	.erase = gd32f1x_erase,
	.write = gd32f1x_write,
	.read = default_flash_read,
	.probe = gd32f1x_probe,
	.auto_probe = gd32f1x_auto_probe,
	.erase_check = default_flash_blank_check,
	.free_driver_priv = default_flash_free_driver_priv,
};
