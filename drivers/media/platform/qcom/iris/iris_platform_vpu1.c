// SPDX-License-Identifier: GPL-2.0-only
/*
 * Platform data for Iris1 (Iris 1.x) video cores, HFI Gen1 firmware only.
 *
 * SM7250 values come from Qualcomm's downstream msm-4.19 video driver
 * (msm_vidc_platform.c lito_data, lito-vidc.dtsi). Iris1 support in this
 * driver follows the SM8150 port in https://github.com/CFM880/nabu-iris
 * (GPL-2.0), derived from the postmarketOS SM8150 kernel work.
 */

#include "iris_core.h"
#include "iris_platform_common.h"
#include "iris_vpu_buffer.h"
#include "iris_vpu_common.h"

#define IRIS1_WRAPPER_INTR_STATUS_A2HWD_BMSK	BIT(4)

/*
 * No Iris1 image is in linux-firmware; boards are expected to name their
 * signed image (.mbn or split .mdt) with the firmware-name property.
 */
static const struct iris_firmware_desc iris_vpu10_p2_gen1_desc = {
	.firmware_data = &iris_hfi_gen1_iris1_data,
	.get_vpu_buffer_size = iris_vpu_ar50lt_gen1_buf_size,
	.fwname = "qcom/vpu/vpu10_p2.mbn",
};

static const u32 iris_fmts_vpu1_dec[] = {
	V4L2_PIX_FMT_H264,
	V4L2_PIX_FMT_HEVC,
	V4L2_PIX_FMT_VP9,
};

static struct platform_inst_caps platform_inst_cap_sm7250 = {
	.min_frame_width = 96,
	.max_frame_width = 5760,
	.min_frame_height = 96,
	.max_frame_height = 5760,
	/* (5760 * 2880) / 256 */
	.max_mbpf = 64800,
	.mb_cycles_vsp = 25,
	.mb_cycles_vpp = 200,
	.max_frame_rate = MAXIMUM_FPS,
	.max_operating_rate = MAXIMUM_FPS,
};

static const struct icc_info iris_icc_info_sm7250[] = {
	{ "cpu-cfg",    1000, 1000    },
	{ "video-mem",  1000, 6533000 },
};

static const struct bw_info sm7250_bw_table_dec[] = {
	{ ((3840 * 2160) / 256) * 60, 1896000, },
	{ ((3840 * 2160) / 256) * 30,  968000, },
	{ ((1920 * 1080) / 256) * 60,  618000, },
	{ ((1920 * 1080) / 256) * 30,  318000, },
};

/* MVSC, MVS0 and MVS1 (CVP) GDSCs, see IRIS1_CVP_POWER_DOMAIN */
static const char * const sm7250_pmdomain_table[] = { "venus", "vcodec0", "cvp" };

static const char * const sm7250_opp_pd_table[] = { "cx" };

static const struct platform_clk_data sm7250_clk_table[] = {
	{IRIS_CTRL_CLK,     "core"        },
	{IRIS_AXI_CLK,      "bus"         },
	{IRIS_AHB_CLK,      "iface"       },
	{IRIS_HW_CLK,       "vcodec_core" },
	{IRIS_HW_AHB_CLK,   "vcodec_bus"  },
	{IRIS_CVP_CLK,      "cvp_core"    },
	{IRIS_CVP_AXI_CLK,  "cvp_bus"     },
};

static const char * const sm7250_opp_clk_table[] = {
	"vcodec_core",
	NULL,
};

static const struct tz_cp_config tz_cp_config_sm7250[] = {
	{
		.cp_start = 0,
		.cp_size = 0x25800000,
		.cp_nonpixel_start = 0x01000000,
		.cp_nonpixel_size = 0x24800000,
	},
};

const struct iris_platform_data sm7250_data = {
	.firmware_desc_gen1 = &iris_vpu10_p2_gen1_desc,
	.vpu_ops = &iris_vpu1_ops,
	.icc_tbl = iris_icc_info_sm7250,
	.icc_tbl_size = ARRAY_SIZE(iris_icc_info_sm7250),
	.bw_tbl_dec = sm7250_bw_table_dec,
	.bw_tbl_dec_size = ARRAY_SIZE(sm7250_bw_table_dec),
	.pmdomain_tbl = sm7250_pmdomain_table,
	.pmdomain_tbl_size = ARRAY_SIZE(sm7250_pmdomain_table),
	.opp_pd_tbl = sm7250_opp_pd_table,
	.opp_pd_tbl_size = ARRAY_SIZE(sm7250_opp_pd_table),
	.clk_tbl = sm7250_clk_table,
	.clk_tbl_size = ARRAY_SIZE(sm7250_clk_table),
	.opp_clk_tbl = sm7250_opp_clk_table,
	/* Upper bound of DMA address range */
	.dma_mask = 0xe0000000 - 1,
	.inst_iris_fmts = iris_fmts_vpu1_dec,
	.inst_iris_fmts_size = ARRAY_SIZE(iris_fmts_vpu1_dec),
	.inst_caps = &platform_inst_cap_sm7250,
	.tz_cp_config_data = tz_cp_config_sm7250,
	.tz_cp_config_data_size = ARRAY_SIZE(tz_cp_config_sm7250),
	.num_vpp_pipe = 2,
	.wd_intr_mask = IRIS1_WRAPPER_INTR_STATUS_A2HWD_BMSK,
	.icc_ib_multiplier = 1,
	.max_session_count = 16,
	/* ((3840 * 2176) / 256) * 4 */
	.max_core_mbpf = 130560,
	/* UHD@30 decode + UHD@30 encode, ((3840 * 2176) / 256) * 60 */
	.max_core_mbps = 1958400,
};
