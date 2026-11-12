/*
 *  Copyright (C) 2018-2026 Texas Instruments Incorporated
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *    Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 *    Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the
 *    distribution.
 *
 *    Neither the name of Texas Instruments Incorporated nor the names of
 *    its contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
 *  A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 *  OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 *  SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 *  LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 *  DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 *  THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 *  (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 *  OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

/**
 *  \file sciclient_ccs_init.c
 *
 *  \brief Implementation of the flashing menu after System firmware boot + BoardCfg setting for CCS
 *      (Dev-boot / JTAG) bring-up on AM62x.
 */

/* ========================================================================== */
/*                             Include Files                                  */
/* ========================================================================== */

#include <stdint.h>
#include <string.h>
#include <stdio.h>

#if defined ENABLE_SCICLIENT_DIRECT

#include <drivers/device_manager/sciclient.h>
#else
#include <drivers/sciclient.h>
#endif


#include <drivers/sciclient/sciclient_default_boardcfg/am62x/sciclient_defaultBoardcfg_rm_hex.h>
#include <drivers/sciclient/sciclient_default_boardcfg/am62x/sciclient_defaultBoardcfg_pm_hex.h>
#include "ti_drivers_open_close.h"
#include "ti_board_open_close.h"
#include "ti_drivers_config.h"


extern DDR_EccRegion gDdrEccRegion;
extern uint32_t DDRSS_ctlReg[];
extern uint32_t DDRSS_phyIndepReg[];
extern uint32_t DDRSS_phyReg[];
extern uint16_t DDRSS_ctlRegNum[];
extern uint16_t DDRSS_phyIndepRegNum[];
extern uint16_t DDRSS_phyRegNum[];

static Udma_InitPrms gUdmaInitPrms[CONFIG_UDMA_NUM_INSTANCES] =
{
    {
        .instId             = UDMA_INST_ID_BCDMA_0,
        .skipGlobalEventReg = FALSE,
        .virtToPhyFxn       = Udma_defaultVirtToPhyFxn,
        .phyToVirtFxn       = Udma_defaultPhyToVirtFxn,
    },
};

static DDR_Params gDdrParams =
{
    .clk1Freq              = 400000000,
    .clk2Freq              = 400000000,
    .ddrssCtlReg           = DDRSS_ctlReg,
    .ddrssPhyIndepReg      = DDRSS_phyIndepReg,
    .ddrssPhyReg           = DDRSS_phyReg,
    .ddrssCtlRegNum        = DDRSS_ctlRegNum,
    .ddrssPhyIndepRegNum   = DDRSS_phyIndepRegNum,
    .ddrssPhyRegNum        = DDRSS_phyRegNum,
    .ddrssCtlRegCount      = 423U,
    .ddrssPhyIndepRegCount = 345U,
    .ddrssPhyRegCount      = 507U,
    .fshcount              = 6,
    .sdramIdx              = 15U,
    .enableEccFlag         = 1,
    .eccRegion             = &gDdrEccRegion,
};







int32_t app_system_init(void)
{
    int32_t status;
    Sciclient_ConfigPrms_t pCfgPrms;

    static uint8_t boardCfgLowPM[] = SCICLIENT_BOARDCFG_PM;

    pCfgPrms.inPmPrms.boardConfigLow  = (uint32_t)boardCfgLowPM;
    pCfgPrms.inPmPrms.boardConfigHigh = 0U;
    pCfgPrms.inPmPrms.boardConfigSize = 0U;
    pCfgPrms.inPmPrms.devGrp          = DEVGRP_ALL;

    static uint8_t boardCfgLowRM[] = SCICLIENT_BOARDCFG_RM;
    pCfgPrms.inRmPrms.boardConfigLow  = (uint32_t)boardCfgLowRM;
    pCfgPrms.inRmPrms.boardConfigHigh = 0U;
    pCfgPrms.inRmPrms.boardConfigSize = SCICLIENT_BOARDCFG_RM_SIZE_IN_BYTES;
    pCfgPrms.inRmPrms.devGrp          = DEVGRP_ALL;
    pCfgPrms.opModeFlag               = SCICLIENT_SERVICE_OPERATION_MODE_POLLED;
    pCfgPrms.isSecureMode             = 0U;
    pCfgPrms.skipLocalBoardCfgProcess = 0U;

    status = Sciclient_init(&pCfgPrms);
    if (status == SystemP_SUCCESS)
    {
        DebugP_log("Sciclient_init have passed!!\r\n");

        CycleCounterP_init(SOC_getSelfCpuClk());

        PowerClock_init();
        Pinmux_init();
        Drivers_uartInit();

        OSPI_init();
        MMCSD_init();

        {
            uint32_t instId;
            int32_t  udmaStatus = UDMA_SOK;

            for (instId = 0U; instId < CONFIG_UDMA_NUM_INSTANCES; instId++)
            {
                udmaStatus += Udma_init(&gUdmaDrvObj[instId], &gUdmaInitPrms[instId]);
                DebugP_assert(UDMA_SOK == udmaStatus);
            }
        }

        Board_init();

        status = DDR_init(&gDdrParams);
        DebugP_assertNoLog(status == SystemP_SUCCESS);
        while (!DDR_isInitDone())
        {
            ClockP_usleep(100);
        }
    }

    return status;
}
