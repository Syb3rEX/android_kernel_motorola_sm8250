/* SPDX-License-Identifier: (GPL-2.0-only OR BSD-2-Clause) */
/*
 * Copyright (c) 2018-2019, The Linux Foundation. All rights reserved.
 */

#ifndef _DT_BINDINGS_CLK_QCOM_VIDEO_CC_SM7250_H
#define _DT_BINDINGS_CLK_QCOM_VIDEO_CC_SM7250_H

/* VIDEO_CC clocks */
#define VIDEO_CC_APB_CLK		0
#define VIDEO_CC_IRIS_CLK_SRC		1
#define VIDEO_CC_MVS0_AXI_CLK		2
#define VIDEO_CC_MVS0_CORE_CLK		3
#define VIDEO_CC_MVS1_AXI_CLK		4
#define VIDEO_CC_MVS1_CORE_CLK		5
#define VIDEO_CC_MVSC_CORE_CLK		6
#define VIDEO_CC_MVSC_CTL_AXI_CLK	7
#define VIDEO_CC_SLEEP_CLK		8
#define VIDEO_CC_SLEEP_CLK_SRC		9
#define VIDEO_CC_VENUS_AHB_CLK		10
#define VIDEO_CC_XO_CLK_SRC		11
#define VIDEO_CC_PLL0			12

/* VIDEO_CC resets */
#define VIDEO_CC_INTERFACE_BCR		0
#define VIDEO_CC_MVS0_BCR		1
#define VIDEO_CC_MVS1_BCR		2
#define VIDEO_CC_MVSC_BCR		3

/* VIDEO_CC GDSCs */
#define MVSC_GDSC			0
#define MVS0_GDSC			1
#define MVS1_GDSC			2

#endif
