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

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ti_drivers_config.h"
#include "ti_drivers_open_close.h"
#include "ti_board_open_close.h"
#if defined ENABLE_SCICLIENT_DIRECT
#include <drivers/device_manager/sciclient.h>
#else
#include <drivers/sciclient.h>
#endif
#include <drivers/bootloader.h>
#include <drivers/bootloader/bootloader_uniflash.h>
#include <drivers/ddr.h>
#include <kernel/dpl/DebugP.h>

extern int32_t app_system_init(void);

#define FILE_MAX_SIZE (0x800000U)
uint8_t gFileBuf[FILE_MAX_SIZE] __attribute__((aligned(128), section(".bss.filebuf")));


#define VERIFY_BUF_MAX_SIZE (0x800000U)
uint8_t gVerifyBuf[VERIFY_BUF_MAX_SIZE] __attribute__((aligned(128), section(".bss.filebuf")));

#define INPUT_STR_MAX_LEN (16U)
static char gInputStr[INPUT_STR_MAX_LEN];

#define FILE_NAME_MAX_LEN (384U)
static char gFilename[FILE_NAME_MAX_LEN];

char gMainMenu[] = {
    " \r\n"
    " \r\n"
    " ==================\r\n"
    " JTAG Uniflash Menu\r\n"
    " ==================\r\n"
    " \r\n"
    " 1: Erase Complete Flash\r\n"
    " 2: Write File to Flash and Verify\r\n"
    " 3: Verify file in Flash\r\n"
    " \r\n"
    " x: Exit\r\n"
    " \r\n"
    " Enter Choice: "
};

int32_t sbl_jtag_uniflash_load_file(char optype)
{
    int32_t status = SystemP_SUCCESS;
    uint32_t offset;
    uint32_t fileSize;
    uint32_t eraseBlkSize;
    uint32_t flashSize;
    FILE *fp;

    DebugP_log("\r\n");
    DebugP_log(" Enter file name along with path to write or verify : ");
    gets(gFilename);
    fp = fopen(gFilename, "rb");
    if (fp == NULL)
    {
        DebugP_log(" [FLASH WRITER] Unable to open file %s !!!\r\n", gFilename);
        status = SystemP_FAILURE;
    }
    if (status == SystemP_SUCCESS)
    {
        fseek(fp, 0, SEEK_END);
        fileSize = ftell(fp);
        fseek(fp, 0, SEEK_SET);
        fclose(fp);

        if (fileSize > FILE_MAX_SIZE)
        {
            DebugP_log(" [FLASH WRITER] File is too large to flash !!!\r\n");
            status = SystemP_FAILURE;
        }
    }
    if (status == SystemP_SUCCESS)
    {
        DebugP_log(" Enter flash offset (in hex format) : ");
        gets(gInputStr);
        offset = strtol(gInputStr, NULL, INPUT_STR_MAX_LEN);
    }
    if (status == SystemP_SUCCESS)
    {
        Flash_Attrs *flashAttrs = Flash_getAttrs(CONFIG_FLASH0);
        if (flashAttrs == NULL)
        {
            status = SystemP_FAILURE;
            DebugP_log(" [FLASH WRITER] Flash attributes are invalid !!!\r\n");
        }
        else
        {
            eraseBlkSize = flashAttrs->blockSize;
            flashSize    = flashAttrs->flashSize;

            if ((offset % eraseBlkSize) != 0)
            {
                DebugP_log(" [FLASH WRITER] Flash offset MUST be multiple of erase block size of 0x%08x !!!\r\n",
                           eraseBlkSize);
                status = SystemP_FAILURE;
            }
            if ((offset + fileSize) > flashSize)
            {
                DebugP_log(" [FLASH WRITER] Flash offset + file size MUST be <= flash size of %d bytes !!!\r\n",
                           flashSize);
                status = SystemP_FAILURE;
            }
        }
    }
    if (status == SystemP_SUCCESS)
    {
        /* convert any '\' path separators to '/' */
        uint32_t i = 0;
        while (gFilename[i] != 0)
        {
            if (gFilename[i] == '\\')
            {
                gFilename[i] = '/';
            }
            i++;
        }

        /* clear buffer to avoid comparing/flashing stale data */
        memset(gFileBuf, 0, FILE_MAX_SIZE);

        Bootloader_UniflashFileHeader uniflashHeader;
        uniflashHeader.magicNumber     = BOOTLOADER_UNIFLASH_FILE_HEADER_MAGIC_NUMBER;
        uniflashHeader.offset          = offset;
        uniflashHeader.actualFileSize  = fileSize;

        if (optype == '2')
        {
            uniflashHeader.operationTypeAndFlags = BOOTLOADER_UNIFLASH_OPTYPE_FLASH;
        }
        else if (optype == '3')
        {
            uniflashHeader.operationTypeAndFlags = BOOTLOADER_UNIFLASH_OPTYPE_FLASH_VERIFY;
        }
        else
        {
            uniflashHeader.operationTypeAndFlags = 0U;
        }

        if (uniflashHeader.operationTypeAndFlags == 0U)
        {
            status = SystemP_FAILURE;
        }
        else
        {
            memcpy(gFileBuf, (void *)&uniflashHeader, sizeof(uniflashHeader));

            DebugP_log(" Enter below commands in CCS scripting console to load the file data to memory.\r\n");
            DebugP_log(" AFTER the file load is done, enter '1' to continue ...\r\n");
            DebugP_log("\r\n");
            DebugP_log(" var session = ds.openSession(\"MAIN_Cortex_R5_0_0\");\r\n");
            DebugP_log(" session.memory.loadBinary(0x%08x, \"%s\");",
                       (unsigned int)(uintptr_t)(gFileBuf + sizeof(uniflashHeader)), gFilename);
            DebugP_log("\r\n");

            do
            {
                gets(gInputStr);
            } while (gInputStr[0] != '1');

            Bootloader_UniflashConfig uniflashConfig;
            Bootloader_UniflashResponseHeader respHeader;

            uniflashConfig.flashIndex     = CONFIG_FLASH0;
            uniflashConfig.buf            = gFileBuf;
            uniflashConfig.bufSize        = 0U; /* actual size is in the header */
            uniflashConfig.verifyBuf      = gVerifyBuf;
            uniflashConfig.verifyBufSize  = VERIFY_BUF_MAX_SIZE;

            Bootloader_uniflashProcessFlashCommands(&uniflashConfig, &respHeader);

            if (respHeader.statusCode == BOOTLOADER_UNIFLASH_STATUSCODE_SUCCESS)
            {
                if (optype == '2')
                {
                    DebugP_log(" [FLASH WRITER] Flashing success!!... \r\n");
                }
                else if (optype == '3')
                {
                    DebugP_log(" [FLASH WRITER] Verifying success!!... \r\n");
                }
                status = SystemP_SUCCESS;
            }
            else
            {
                status = SystemP_FAILURE;
            }
        }
    }

    return status;
}

void sbl_jtag_uniflash_erase_all(void)
{
    int32_t status = SystemP_SUCCESS;

    DebugP_log(" [FLASH WRITER] Erasing complete flash ... \r\n");
    DebugP_log(" [FLASH WRITER] This can take few minutes, so please wait ... \r\n");

    Flash_Attrs *flashAttrs = Flash_getAttrs(CONFIG_FLASH0);
    if (flashAttrs == NULL)
    {
        status = SystemP_FAILURE;
    }
    else
    {
        uint32_t blockNum;
        for (blockNum = 0; blockNum < flashAttrs->blockCount; blockNum++)
        {
            status = Flash_eraseBlk(gFlashHandle[CONFIG_FLASH0], blockNum);
            if (status != SystemP_SUCCESS)
            {
                break;
            }
        }
    }

    if (status != SystemP_SUCCESS)
    {
        DebugP_log(" [FLASH WRITER] Erasing complete flash ... ERROR !!!\r\n");
    }
    else
    {
        DebugP_log(" [FLASH WRITER] Erasing complete flash ... SUCCESS !!!\r\n");
    }
}

void app_main(void)
{
    int32_t status = SystemP_SUCCESS;
    char ch[16];

    while(1)
    {
        DebugP_log(gMainMenu);

        gets(ch);

        switch(ch[0])
        {
            case '1':
                sbl_jtag_uniflash_erase_all();
                break;
            case '2':
            case '3':
                status = sbl_jtag_uniflash_load_file(ch[0]);
                if(status != SystemP_SUCCESS)
                {
                    if (ch[0] == '2')
                    {
                        DebugP_log(" [FLASH WRITER] Write Failed !!!\r\n");
                    }
                    else if (ch[0] == '3')
                    {
                        DebugP_log(" [FLASH WRITER] Verify Failed !!!\r\n");
                    }
                }
                break;
            case 'x':
            break;
            default:
                DebugP_log(" Enter valid option !!!\r\n");
            break;
        }
        if(ch[0] == 'x')
            break;
    }

    if(status != SystemP_SUCCESS)
    {
        DebugP_log("Some tests have failed!!\r\n");
    }
    else
    {
        DebugP_log("\r\n");
        DebugP_log(" [FLASH WRITER] Application exited !!!\r\n");
        DebugP_log("All tests have passed!!\r\n");
    }

}

int main(void)
{
    int32_t status;
    Dpl_init();


    status = Bootloader_socOpenFirewalls();

    if (status == SystemP_SUCCESS)
    {
        status = app_system_init();
    }

    if (status == SystemP_SUCCESS)
    {
        Drivers_open();

        status = Board_driversOpen();
        DebugP_assert(status == SystemP_SUCCESS);
    }

    if (status == SystemP_SUCCESS)
    {
        app_main();

        Board_driversClose();
        Drivers_close();
        Board_deinit();
    }
    else
    {
        DebugP_log("Some tests have failed!!\r\n");
    }

    return 0;
}
