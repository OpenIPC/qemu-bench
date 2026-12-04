/*
 * Novatek H.26x decoder (nvt-h26xdec): the check of a job's register
 * image against the access unit it decodes (nvt-h26xdec-check.c).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_NVT_H26XDEC_CHECK_H
#define HW_MISC_NVT_H26XDEC_CHECK_H

typedef struct NvtDecCheck NvtDecCheck;

NvtDecCheck *nvt_dec_check_new(void);
void nvt_dec_check_free(NvtDecCheck *c);
/* forget every stream: the next picture of each is checked from its IRAP */
void nvt_dec_check_reset(NvtDecCheck *c);

/*
 * Check the job the window's registers (regs, the whole register file)
 * describe against its access unit (au, len: Annex B, H.265 with the
 * parameter sets in front of its first slice when there are any).
 * NA51068's H.265 image differs in a few words (na51068).  The stream's
 * state (parameter sets, picture order, references) advances whether or
 * not the image matches.  Returns 0 when it matches (or cannot be
 * checked), else the window offset of the first register found wrong;
 * what was wrong is logged as LOG_GUEST_ERROR.
 */
uint32_t nvt_dec_check_h264(NvtDecCheck *c, const uint32_t *regs,
                            const uint8_t *au, size_t len);
uint32_t nvt_dec_check_h265(NvtDecCheck *c, const uint32_t *regs,
                            const uint8_t *au, size_t len, bool na51068);

#endif
