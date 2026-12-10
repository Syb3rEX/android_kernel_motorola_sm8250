// SPDX-License-Identifier: GPL-2.0-only
/*
 * Iris1 (Iris 1.x, "IRIS1" in Qualcomm's downstream msm_vidc driver) VPU ops.
 *
 * Iris1 keeps the Venus v4 register layout: the CPU control registers sit at
 * 0xd2000, the CPU interrupt controller at 0xdf000 and the wrapper at 0xe0000,
 * unlike the Iris2 layout described in iris_vpu_register_defines.h.
 *
 * Register facts and the power/boot sequence follow Qualcomm's downstream
 * msm-4.19 video driver (techpack/video/msm/vidc: hfi_io_common.h,
 * hfi_iris1.c, hfi_common.c iris1_ops). The approach of driving Iris1 from
 * this driver comes from the SM8150 port in https://github.com/CFM880/nabu-iris
 * (GPL-2.0), itself derived from the postmarketOS SM8150 kernel work.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>

#include "iris_core.h"
#include "iris_vpu_common.h"

#define IRIS1_CPU_BASE_OFFS			0x000c0000
#define IRIS1_CPU_CS_BASE_OFFS			(IRIS1_CPU_BASE_OFFS + 0x12000)
#define IRIS1_CPU_IC_BASE_OFFS			(IRIS1_CPU_BASE_OFFS + 0x1f000)
#define IRIS1_WRAPPER_BASE_OFFS			0x000e0000

#define IRIS1_CPU_CS_A2HSOFTINTCLR		(IRIS1_CPU_CS_BASE_OFFS + 0x1c)
#define IRIS1_HFI_DSP_QTBL_ADDR			(IRIS1_CPU_CS_BASE_OFFS + 0x34)
#define IRIS1_HFI_DSP_UC_REGION_ADDR		(IRIS1_CPU_CS_BASE_OFFS + 0x38)
#define IRIS1_HFI_DSP_UC_REGION_SIZE		(IRIS1_CPU_CS_BASE_OFFS + 0x3c)
#define IRIS1_CTRL_INIT				(IRIS1_CPU_CS_BASE_OFFS + 0x48)
#define IRIS1_CTRL_STATUS			(IRIS1_CPU_CS_BASE_OFFS + 0x4c)
#define IRIS1_QTBL_INFO				(IRIS1_CPU_CS_BASE_OFFS + 0x50)
#define IRIS1_QTBL_ADDR				(IRIS1_CPU_CS_BASE_OFFS + 0x54)
#define IRIS1_SFR_ADDR				(IRIS1_CPU_CS_BASE_OFFS + 0x5c)
#define IRIS1_UC_REGION_ADDR			(IRIS1_CPU_CS_BASE_OFFS + 0x64)
#define IRIS1_UC_REGION_SIZE			(IRIS1_CPU_CS_BASE_OFFS + 0x68)

#define IRIS1_CPU_IC_SOFTINT			(IRIS1_CPU_IC_BASE_OFFS + 0x18)
#define IRIS1_CPU_IC_SOFTINT_H2A		BIT(15)

#define IRIS1_WRAPPER_INTR_STATUS		(IRIS1_WRAPPER_BASE_OFFS + 0x0c)
#define IRIS1_WRAPPER_INTR_MASK			(IRIS1_WRAPPER_BASE_OFFS + 0x10)
#define IRIS1_WRAPPER_INTR_CLEAR		(IRIS1_WRAPPER_BASE_OFFS + 0x14)
#define IRIS1_WRAPPER_INTR_A2HWD		BIT(4)
#define IRIS1_WRAPPER_INTR_A2HCPU		BIT(2)
#define IRIS1_WRAPPER_CPU_CLOCK_CONFIG		(IRIS1_WRAPPER_BASE_OFFS + 0x2000)
#define IRIS1_WRAPPER_CPU_CGC_DIS		(IRIS1_WRAPPER_BASE_OFFS + 0x2010)
#define IRIS1_WRAPPER_CPU_STATUS		(IRIS1_WRAPPER_BASE_OFFS + 0x2014)
#define IRIS1_CPU_STATUS_WFI			BIT(0)

#define IRIS1_CTRL_ERROR_STATUS_MASK		0xfe
#define IRIS1_CTRL_ERROR_UC_REGION		0x4
#define IRIS1_CTRL_STATUS_PC_READY		BIT(8)
#define IRIS1_CTRL_INIT_IDLE_MSG		BIT(30)

/* The third power domain of the Iris1 platforms is the MVS1 (CVP) core. */
#define IRIS1_CVP_POWER_DOMAIN			2

static struct device *iris_vpu1_cvp_pd(struct iris_core *core)
{
	return core->pmdomain_tbl->pd_devs[IRIS1_CVP_POWER_DOMAIN];
}

static void iris_vpu1_interrupt_init(struct iris_core *core)
{
	u32 mask_val;

	mask_val = readl(core->reg_base + IRIS1_WRAPPER_INTR_MASK);
	mask_val &= ~(IRIS1_WRAPPER_INTR_A2HWD | IRIS1_WRAPPER_INTR_A2HCPU);
	writel(mask_val, core->reg_base + IRIS1_WRAPPER_INTR_MASK);
}

static void iris_vpu1_set_preset_registers(struct iris_core *core)
{
	/* Ungate the firmware CPU clocks once the controller clocks are on. */
	writel(0, core->reg_base + IRIS1_WRAPPER_CPU_CGC_DIS);
	writel(0, core->reg_base + IRIS1_WRAPPER_CPU_CLOCK_CONFIG);
}

static void iris_vpu1_setup_ucregion_memory_map(struct iris_core *core)
{
	u32 queue_size, region_size, qtbl_addr;

	/* Same queue layout as the other platforms, see iris_hfi_queues_init() */
	queue_size = ALIGN(sizeof(struct iris_hfi_queue_table_header) +
			   (IFACEQ_QUEUE_SIZE * IFACEQ_NUMQ), SZ_4K);
	region_size = ALIGN(SFR_SIZE + queue_size, SZ_1M);
	qtbl_addr = (u32)core->iface_q_table_daddr;

	writel(qtbl_addr, core->reg_base + IRIS1_UC_REGION_ADDR);
	writel(region_size, core->reg_base + IRIS1_UC_REGION_SIZE);
	writel(qtbl_addr, core->reg_base + IRIS1_QTBL_ADDR);
	writel(BIT(0), core->reg_base + IRIS1_QTBL_INFO);

	if (core->sfr_daddr)
		writel((u32)core->sfr_daddr, core->reg_base + IRIS1_SFR_ADDR);

	/*
	 * Iris1 has a second queue table for the DSP (CVP) path. The firmware
	 * expects it to be programmed; point it at the CPU queues as the
	 * downstream driver does when CVP is not driven by the host.
	 */
	writel(qtbl_addr, core->reg_base + IRIS1_HFI_DSP_QTBL_ADDR);
	writel(qtbl_addr, core->reg_base + IRIS1_HFI_DSP_UC_REGION_ADDR);
	writel(region_size, core->reg_base + IRIS1_HFI_DSP_UC_REGION_SIZE);
}

static int iris_vpu1_boot_firmware(struct iris_core *core)
{
	u32 ctrl_status = 0, count = 0, max_tries = 1000;

	iris_vpu1_setup_ucregion_memory_map(core);

	writel(BIT(0), core->reg_base + IRIS1_CTRL_INIT);

	while (!ctrl_status && count < max_tries) {
		ctrl_status = readl(core->reg_base + IRIS1_CTRL_STATUS);
		if ((ctrl_status & IRIS1_CTRL_ERROR_STATUS_MASK) == IRIS1_CTRL_ERROR_UC_REGION) {
			dev_err(core->dev, "invalid setting for uc_region\n");
			return -EINVAL;
		}

		usleep_range(50, 100);
		count++;
	}

	if (count >= max_tries) {
		dev_err(core->dev, "error booting up iris firmware\n");
		return -ETIME;
	}

	return 0;
}

static void iris_vpu1_raise_interrupt(struct iris_core *core)
{
	writel(IRIS1_CPU_IC_SOFTINT_H2A, core->reg_base + IRIS1_CPU_IC_SOFTINT);
}

static void iris_vpu1_clear_interrupt(struct iris_core *core)
{
	u32 intr_status, mask;

	intr_status = readl(core->reg_base + IRIS1_WRAPPER_INTR_STATUS);
	mask = IRIS1_WRAPPER_INTR_A2HCPU | core->iris_platform_data->wd_intr_mask |
	       IRIS1_CTRL_INIT_IDLE_MSG;

	if (intr_status & mask)
		core->intr_status |= intr_status;

	writel(1, core->reg_base + IRIS1_CPU_CS_A2HSOFTINTCLR);
	/* Unlike Iris2, the wrapper interrupt has to be acknowledged too. */
	writel(intr_status, core->reg_base + IRIS1_WRAPPER_INTR_CLEAR);
}

static bool iris_vpu1_pc_ready(struct iris_core *core)
{
	u32 ctrl_status = readl(core->reg_base + IRIS1_CTRL_STATUS);
	u32 cpu_status = readl(core->reg_base + IRIS1_WRAPPER_CPU_STATUS);

	return (cpu_status & IRIS1_CPU_STATUS_WFI) &&
	       (ctrl_status & IRIS1_CTRL_STATUS_PC_READY);
}

static int iris_vpu1_prepare_pc(struct iris_core *core)
{
	u32 ctrl_status, wfi_status;
	bool ready;
	int ret;

	ctrl_status = readl(core->reg_base + IRIS1_CTRL_STATUS);
	if (ctrl_status & IRIS1_CTRL_STATUS_PC_READY)
		return 0;

	wfi_status = readl(core->reg_base + IRIS1_WRAPPER_CPU_STATUS) & IRIS1_CPU_STATUS_WFI;
	if (!wfi_status || !(ctrl_status & IRIS1_CTRL_INIT_IDLE_MSG))
		goto skip_power_off;

	ret = core->hfi_sys_ops->sys_pc_prep(core);
	if (ret)
		goto skip_power_off;

	ret = read_poll_timeout(iris_vpu1_pc_ready, ready, ready, 250, 2500, false, core);
	if (ret)
		goto skip_power_off;

	return 0;

skip_power_off:
	dev_err(core->dev, "skip power collapse, wfi=%#x, ctrl=%#x\n",
		readl(core->reg_base + IRIS1_WRAPPER_CPU_STATUS),
		readl(core->reg_base + IRIS1_CTRL_STATUS));

	return -EAGAIN;
}

static int iris_vpu1_power_on_controller(struct iris_core *core)
{
	int ret;

	ret = iris_enable_power_domains(core, core->pmdomain_tbl->pd_devs[IRIS_CTRL_POWER_DOMAIN]);
	if (ret)
		return ret;

	ret = iris_prepare_enable_clock(core, IRIS_AXI_CLK);
	if (ret)
		goto err_disable_power;

	ret = iris_prepare_enable_clock(core, IRIS_CTRL_CLK);
	if (ret)
		goto err_disable_axi_clock;

	ret = iris_prepare_enable_clock(core, IRIS_AHB_CLK);
	if (ret)
		goto err_disable_ctrl_clock;

	return 0;

err_disable_ctrl_clock:
	iris_disable_unprepare_clock(core, IRIS_CTRL_CLK);
err_disable_axi_clock:
	iris_disable_unprepare_clock(core, IRIS_AXI_CLK);
err_disable_power:
	iris_disable_power_domains(core, core->pmdomain_tbl->pd_devs[IRIS_CTRL_POWER_DOMAIN]);

	return ret;
}

static int iris_vpu1_power_off_controller(struct iris_core *core)
{
	/* Iris1 has no NoC low-power handshake, the downstream driver just gates. */
	iris_disable_unprepare_clock(core, IRIS_AHB_CLK);
	iris_disable_unprepare_clock(core, IRIS_CTRL_CLK);
	iris_disable_unprepare_clock(core, IRIS_AXI_CLK);
	iris_disable_power_domains(core, core->pmdomain_tbl->pd_devs[IRIS_CTRL_POWER_DOMAIN]);

	return 0;
}

static int iris_vpu1_power_on_hw(struct iris_core *core)
{
	struct device *cvp_pd = iris_vpu1_cvp_pd(core);
	int ret;

	ret = iris_enable_power_domains(core, core->pmdomain_tbl->pd_devs[IRIS_HW_POWER_DOMAIN]);
	if (ret)
		return ret;

	ret = iris_prepare_enable_clock(core, IRIS_HW_AHB_CLK);
	if (ret)
		goto err_disable_power;

	ret = iris_prepare_enable_clock(core, IRIS_HW_CLK);
	if (ret)
		goto err_disable_hw_bus_clock;

	/*
	 * The downstream driver always powers the MVS1 (CVP) core together with
	 * the codec, even when CVP is unused; keep the same state for the
	 * firmware.
	 */
	ret = pm_runtime_resume_and_get(cvp_pd);
	if (ret)
		goto err_disable_hw_clock;

	ret = iris_prepare_enable_clock(core, IRIS_CVP_AXI_CLK);
	if (ret)
		goto err_disable_cvp_power;

	ret = iris_prepare_enable_clock(core, IRIS_CVP_CLK);
	if (ret)
		goto err_disable_cvp_bus_clock;

	return 0;

err_disable_cvp_bus_clock:
	iris_disable_unprepare_clock(core, IRIS_CVP_AXI_CLK);
err_disable_cvp_power:
	pm_runtime_put_sync(cvp_pd);
err_disable_hw_clock:
	iris_disable_unprepare_clock(core, IRIS_HW_CLK);
err_disable_hw_bus_clock:
	iris_disable_unprepare_clock(core, IRIS_HW_AHB_CLK);
err_disable_power:
	iris_disable_power_domains(core, core->pmdomain_tbl->pd_devs[IRIS_HW_POWER_DOMAIN]);

	return ret;
}

static void iris_vpu1_power_off_hw(struct iris_core *core)
{
	struct device *cvp_pd = iris_vpu1_cvp_pd(core);

	dev_pm_genpd_set_hwmode(cvp_pd, false);
	iris_disable_unprepare_clock(core, IRIS_CVP_CLK);
	iris_disable_unprepare_clock(core, IRIS_CVP_AXI_CLK);
	pm_runtime_put_sync(cvp_pd);

	dev_pm_genpd_set_hwmode(core->pmdomain_tbl->pd_devs[IRIS_HW_POWER_DOMAIN], false);
	iris_disable_unprepare_clock(core, IRIS_HW_CLK);
	iris_disable_unprepare_clock(core, IRIS_HW_AHB_CLK);
	iris_disable_power_domains(core, core->pmdomain_tbl->pd_devs[IRIS_HW_POWER_DOMAIN]);
}

static int iris_vpu1_set_hwmode(struct iris_core *core)
{
	struct device *hw_pd = core->pmdomain_tbl->pd_devs[IRIS_HW_POWER_DOMAIN];
	int ret;

	/*
	 * Hand both codec GDSCs over to the firmware after boot, as the
	 * downstream driver does for its "support-hw-trigger" regulators.
	 * Iris1 has no AHB2AXI bridge reset register to toggle here.
	 */
	ret = dev_pm_genpd_set_hwmode(hw_pd, true);
	if (ret)
		return ret;

	/* Like downstream, a CVP GDSC without HW control just stays on. */
	ret = dev_pm_genpd_set_hwmode(iris_vpu1_cvp_pd(core), true);
	if (ret && ret != -EOPNOTSUPP) {
		dev_pm_genpd_set_hwmode(hw_pd, false);
		return ret;
	}

	return 0;
}

const struct vpu_ops iris_vpu1_ops = {
	.power_off_hw = iris_vpu1_power_off_hw,
	.power_on_hw = iris_vpu1_power_on_hw,
	.power_off_controller = iris_vpu1_power_off_controller,
	.power_on_controller = iris_vpu1_power_on_controller,
	.calc_freq = iris_vpu2_calculate_frequency,
	.set_hwmode = iris_vpu1_set_hwmode,
	.set_preset_registers = iris_vpu1_set_preset_registers,
	.interrupt_init = iris_vpu1_interrupt_init,
	.boot_firmware = iris_vpu1_boot_firmware,
	.raise_interrupt = iris_vpu1_raise_interrupt,
	.clear_interrupt = iris_vpu1_clear_interrupt,
	.prepare_pc = iris_vpu1_prepare_pc,
};
